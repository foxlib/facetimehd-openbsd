/*	$OpenBSD$	*/
/*
 * Broadcom FacetimeHD (BCM1570 / BCM15700A2) bring-up scaffold for OpenBSD 7.8.
 *
 * Current scope (debug bring-up only):
 *  - Map BAR0 (0x10, 64KB) - S2 PLL/DDR control registers
 *  - Map BAR1 (0x18, optional) - DDR memory aperture
 *  - Map BAR2 (0x20, optional) - ISP registers
 *  - D0: read-only snapshot (GLB + PCIe GLUE + a few S2/DDR regs)
 *  - D1: init S2 PCIe link (GLUE D000/D120/D124/D128/D12C)
 *  - D1: minimal PLL reset sequence (S2 PLL regs 0x2C/0x100/0x14)
 *  - D2: program PLL params (refclk-dependent) + poll LOCK + set BYPASS
 *  - D3: DDR PHY soft reset sequence (A8/9C) + poll DDR busy
 *  - D4: DDR preinit "Wingardium leviosa" (0x1100..0x111C = 0x203)
 *  - D6: Main DDR controller SOC init (PLL stages 1-3, VDL, STRAP, memory test)
 *  - D7: BAR1 sanity check
 *  - D8: Post-DDR glue kicks
 *  - D9: ISP prepare
 */

#include <sys/param.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/types.h>
#include <sys/cdefs.h>
#include <sys/errno.h>
#include <sys/malloc.h>

#include <dev/acpi/acpivar.h>
#include <dev/acpi/acpidev.h>
#include <dev/acpi/amltypes.h>

#include <machine/bus.h>

#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>

/* Tunables */
#define FTHD_LOG_MMIO		1
#define FTHD_D1_ENABLE		1
#define FTHD_D2_ENABLE		1
#define FTHD_D3_ENABLE		1
#define FTHD_D4_ENABLE		1
#define FTHD_D6_ENABLE		1
#define FTHD_D7_ENABLE		0
#define FTHD_D8_ENABLE		1
#define FTHD_D9_ENABLE		1
#define FTHD_BAR1_TEST_ENABLE	0	/* run a small BAR1 memory test */

#define FTHD_D10_ENABLE		1

#define FTHD_ISP_WAKE_RETRIES	1000
#define FTHD_ISP_WAKE_DELAY_US	10000	/* 10ms */

#define FTHD_FW_ALIGN		0x1000
#define FTHD_FW_MAX		(8 * 1024 * 1024)	/* 8MB как Linux */

#define FTHD_D11_ENABLE		1
#define FTHD_D12_ENABLE		1
#define FTHD_D13_ENABLE		1

/* ISP wake poll: 1000 * 10ms = 10s как в Linux */
#define FTHD_ISP_WAKE_RETRIES	1000
#define FTHD_ISP_WAKE_DELAY_US	10000

/* IRQ mask: пока осторожно, включаем только “группу wake” (0xf0) */
#define FTHD_ISP_IRQ_ENABLE_MASK	0x000000f0

/* PCI IDs */
#define PCI_VENDOR_BROADCOM	0x14e4
#define PCI_PRODUCT_BROADCOM_BCM1570	0x1570

/* BAR layout */
#define FTHD_BAR0	0x10
#define FTHD_BAR1	0x18
#define FTHD_BAR2	0x20
#define FTHD_BAR1_MAP_MAX	0x00100000	/* map first 1MB for now */
#define FTHD_BAR2_MAP_MAX	0x00200000	/* BAR2 is 2MB (ISP regs) */

/* Minimal GLB offsets (BAR0) */
#define FTHD_GLB_VERSION	0x0000
#define FTHD_GLB_REVISION	0x0004
#define FTHD_GLB_INT_STATUS	0x0010
#define FTHD_GLB_INT_MASK	0x0014
#define FTHD_GLB_INT_RAW	0x0018

/* PCIe GLUE block (BAR0) */
#define FTHD_GLUE_D000		0xd000
#define FTHD_GLUE_D120		0xd120
#define FTHD_GLUE_D124		0xd124
#define FTHD_GLUE_D128		0xd128
#define FTHD_GLUE_D12C		0xd12c

/* Post-DDR glue kicks (BAR0) */
#define S2_D104                 0xd104
#define S2_D108                 0xd108

/* Minimal ISP reg used before isp_init (BAR2) */
#define ISP_REG_40004           0x40004

/* ISP control/IRQ regs (BAR2) */
#define ISP_FW_CHAN_CTRL	0xc3000
#define ISP_FW_QUEUE_CTRL	0xc3004
#define ISP_FW_SIZE		0xc3008
#define ISP_FW_HEAP_SIZE	0xc300c
#define ISP_FW_HEAP_ADDR	0xc3010
#define ISP_FW_HEAP_SIZE2	0xc3014
#define ISP_REG_C3018		0xc3018
#define ISP_REG_C301C		0xc301c

#define ISP_REG_40004		0x40004
#define ISP_REG_40008		0x40008

#define ISP_IRQ_STATUS		0x41000
#define ISP_IRQ_ENABLE		0x41004
#define ISP_IRQ_CLEAR		0x41024

#define ISP_FW_CHAN_START	0x0128
#define ISP_FW_CHAN_END		0x0220

/* S2 PLL/DDR regs (BAR0) — offsets based on patjak/facetimehd */
#define S2_PLL_REFCLK		0x0004
#define S2_PLL_CMU_STATUS	0x000c
#define S2_PLL_CTRL_14		0x0014
#define S2_PLL_CTRL_20		0x0020
#define S2_PLL_CTRL_24		0x0024
#define S2_PLL_CTRL_2C		0x002c
#define S2_PLL_STATUS_A8	0x00a8
#define S2_PLL_CTRL_9C		0x009c
#define S2_PLL_CTRL_100		0x0100
#define S2_PLL_CTRL_510		0x0510

/* Bit guesses / observed behavior notes:
 *  - REFCLK reg observed 0x0000000a and interpreted as 25MHz in Linux path.
 *    We treat bit 3 (0x8) as "25MHz" selector.
 *  - CMU_STATUS lock is polled on bit15 in Linux comments.
 */
#define S2_PLL_REFCLK_25MHZ	0x00000008
#define S2_PLL_CMU_STATUS_LOCKED	0x00008000
#define S2_PLL_BYPASS		0x00000001

/* DDR status / baseline regs */
#define S2_DDR_2004		0x2004
#define S2_DDR_2008		0x2008
#define S2_DDR_2014		0x2014
#define S2_DDR_STATUS_2018	0x2018
#define S2_DDR_STATUS_BUSY	0x00000001

/* DDR preinit "Wingardium" regs */
#define S2_DDR_REG_1100		0x1100
#define S2_DDR_REG_1104		0x1104
#define S2_DDR_REG_1108		0x1108
#define S2_DDR_REG_110C		0x110c
#define S2_DDR_REG_1110		0x1110
#define S2_DDR_REG_1114		0x1114
#define S2_DDR_REG_1118		0x1118
#define S2_DDR_REG_111C		0x111c

struct facetimehd_softc {
	struct device			sc_dev;
	pci_chipset_tag_t		sc_pc;
	pcitag_t			sc_tag;
	struct pci_attach_args		sc_pa;

	/* BAR0 (S2 PLL/DDR regs) */
	bus_space_tag_t		sc_memt;
	bus_space_handle_t	sc_memh;
	bus_addr_t		sc_membase;
	bus_size_t		sc_memsz;
	int			sc_mem_mapped;

	/* BAR1 (S2 memory aperture / DDR window) */
	bus_space_tag_t		sc_bar1t;
	bus_space_handle_t	sc_bar1h;
	bus_addr_t		sc_bar1base;
	bus_size_t		sc_bar1sz;
	int			sc_bar1_mapped;

	/* BAR2 (ISP regs window) */
	bus_space_tag_t		sc_bar2t;
	bus_space_handle_t	sc_bar2h;
	bus_addr_t		sc_bar2base;
	bus_size_t		sc_bar2sz;
	int			sc_bar2_mapped;

	/* PCIe capabilities */
	int			sc_cap_pm;
	int			sc_cap_pcie;

	int			sc_deferred_d10;

	#if NACPI > 0
		struct acpi_softc	*sc_acpi;
		struct aml_node		*sc_devnode;
	#endif
};

#define FTHD_PRINTF(sc, fmt, ...) \
	printf("%s: " fmt, (sc)->sc_dev.dv_xname, ##__VA_ARGS__)

static int	facetimehd_pci_match(struct device *, void *, void *);
static void	facetimehd_pci_attach(struct device *, struct device *, void *);
static int	facetimehd_pci_detach(struct device *, int);

static uint32_t fthd_rd4(struct facetimehd_softc *, bus_size_t);
static void	 fthd_wr4(struct facetimehd_softc *, bus_size_t, uint32_t);

static void	 fthd_d0_snapshot(struct facetimehd_softc *);
static int	 fthd_bar1_map(struct facetimehd_softc *);
static void	 fthd_bar1_unmap(struct facetimehd_softc *);
static int	 fthd_bar2_map(struct facetimehd_softc *);
static void	 fthd_bar2_unmap(struct facetimehd_softc *);
static uint32_t	 fthd_rd_mem(struct facetimehd_softc *, bus_size_t);
static void	 fthd_wr_mem(struct facetimehd_softc *, bus_size_t, uint32_t);
static uint32_t	 fthd_isp_rd4(struct facetimehd_softc *, bus_size_t);
static void	 fthd_isp_wr4(struct facetimehd_softc *, bus_size_t, uint32_t);
static int	 fthd_ddr_status_busy_poll(struct facetimehd_softc *, int, int);
static int	 fthd_ddr_verify_mem(struct facetimehd_softc *, bus_size_t, int);
static int	 __unused fthd_d6_ddr_controller_soc_init(struct facetimehd_softc *);
static int	 __unused fthd_d7_bar1_sanity(struct facetimehd_softc *);
static void	 __unused fthd_d8_post_ddr_glue(struct facetimehd_softc *);
static void	 __unused fthd_d9_isp_prepare(struct facetimehd_softc *);
static int	 fthd_d1_s2_pcie_link_init(struct facetimehd_softc *);
static int	 fthd_d1_s2_pll_reset(struct facetimehd_softc *);
static int	 fthd_d2_s2_pll_init(struct facetimehd_softc *, uint32_t);
static void	 fthd_pll_dump_cmu(struct facetimehd_softc *, const char *, int);
static int	 fthd_pll_wait_lock(struct facetimehd_softc *, int, int);
static int	 fthd_d3_ddr_phy_soft_reset(struct facetimehd_softc *);
static int	 fthd_d4_ddr_preinit(struct facetimehd_softc *);
static int	 fthd_d1_pll_min(struct facetimehd_softc *);

static void	fthd_mountroot(struct device *);
static void	fthd_defer_d10(struct facetimehd_softc *);

static int	fthd_d10_isp_init(struct facetimehd_softc *);
static int	fthd_isp_load_firmware_bar1(struct facetimehd_softc *,
		    size_t *, size_t *);
static void	fthd_s2_memcpy_toio32(struct facetimehd_softc *, bus_size_t,
		    const void *, size_t);

static int	fthd_isp_acpi_cmpe(struct facetimehd_softc *, int); __unused

static void	fthd_d11_irq_enable(struct facetimehd_softc *);
static int	fthd_d12_video_init(struct facetimehd_softc *);
static int	fthd_d13_start_stream(struct facetimehd_softc *);

struct cfattach facetimehd_ca = {
	sizeof(struct facetimehd_softc),
	facetimehd_pci_match,
	facetimehd_pci_attach,
	facetimehd_pci_detach,
	NULL
};

struct cfdriver facetimehd_cd = {
	NULL,
	"facetimehd",
	DV_DULL
};

static int
facetimehd_pci_match(struct device *parent, void *match, void *aux)
{
	struct pci_attach_args *pa = aux;

	if (PCI_VENDOR(pa->pa_id) != PCI_VENDOR_BROADCOM)
		return 0;
	if (PCI_PRODUCT(pa->pa_id) != PCI_PRODUCT_BROADCOM_BCM1570)
		return 0;

	return 1;
}

static void
facetimehd_pci_attach(struct device *parent, struct device *self, void *aux)
{
	struct facetimehd_softc *sc = (struct facetimehd_softc *)self;
	struct pci_attach_args *pa = aux;
	bus_addr_t base;
	bus_size_t size;

	sc->sc_pc = pa->pa_pc;
	sc->sc_tag = pa->pa_tag;
	sc->sc_pa = *pa;

    #if NACPI > 0
	sc->sc_acpi = NULL;
	sc->sc_devnode = NULL;

	/*
	 * ВАЖНО: node-lookup надо взять 1:1 из dev/pci/dwiic_pci.c,
	 * потому что именно там уже решена задача "PCI device -> AML node".
	 *
	 * Открой dev/pci/dwiic_pci.c вокруг строк ~220..260 и перенеси сюда:
	 *   - как получаются acpi_softc и node
	 *   - sc->sc_acpi = ...
	 *   - sc->sc_devnode = node;
	 */
	{
		struct acpi_softc *acpi_softc = NULL;
		struct aml_node *node = NULL;

		/* TODO: вставь сюда 2-5 строк из dwiic_pci.c (где вычисляется node) */

		sc->sc_acpi = acpi_softc;
		sc->sc_devnode = node;

		if (sc->sc_devnode != NULL)
			FTHD_PRINTF(sc, "ACPI node: %s\n", sc->sc_devnode->name);
		else
			FTHD_PRINTF(sc, "ACPI node: <none>\n");
	}
    #endif

	sc->sc_bar1_mapped = 0;
	sc->sc_bar2_mapped = 0;
	sc->sc_mem_mapped = 0;
	sc->sc_cap_pm = -1;
	sc->sc_cap_pcie = -1;

	(void)pci_get_capability(sc->sc_pc, sc->sc_tag, PCI_CAP_PWRMGMT,
	    &sc->sc_cap_pm, NULL);
	(void)pci_get_capability(sc->sc_pc, sc->sc_tag, PCI_CAP_PCIEXPRESS,
	    &sc->sc_cap_pcie, NULL);

	FTHD_PRINTF(sc, "cap: pm=%d pcie=%d\n", sc->sc_cap_pm, sc->sc_cap_pcie);

	sc->sc_cap_pm = -1;
	sc->sc_cap_pcie = -1;

	(void)pci_get_capability(sc->sc_pc, sc->sc_tag, PCI_CAP_PWRMGMT,
	    &sc->sc_cap_pm, NULL);
	(void)pci_get_capability(sc->sc_pc, sc->sc_tag, PCI_CAP_PCIEXPRESS,
	    &sc->sc_cap_pcie, NULL);

	FTHD_PRINTF(sc, "cap: pm=%d pcie=%d\n", sc->sc_cap_pm, sc->sc_cap_pcie);

	FTHD_PRINTF(sc, "attach begin (vendor=0x%04x product=0x%04x class=0x%06x)\n",
	    PCI_VENDOR(pa->pa_id), PCI_PRODUCT(pa->pa_id), pa->pa_class >> 8);

	/* Map BAR0 only */
	if (pci_mapreg_map(pa, FTHD_BAR0, PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT,
	    0, &sc->sc_memt, &sc->sc_memh, &base, &size, 0) != 0) {
		FTHD_PRINTF(sc, "BAR0 map failed\n");
		return;
	}

	sc->sc_membase = base;
	sc->sc_memsz = size;
	sc->sc_mem_mapped = 1;

	FTHD_PRINTF(sc, "MMIO mapped: BAR0 base=0x%lx size=0x%lx\n",
	    (unsigned long)base, (unsigned long)size);

	/* D0 baseline snapshot */
	fthd_d0_snapshot(sc);

#if FTHD_D1_ENABLE
	FTHD_PRINTF(sc, "D1-CALL: about to run fthd_d1_pll_min\n");
	(void)fthd_d1_pll_min(sc);
	FTHD_PRINTF(sc, "D1-CALL: returned from fthd_d1_pll_min\n");
#else
	FTHD_PRINTF(sc, "D1-CALL: disabled (FTHD_D1_ENABLE=0)\n");
#endif

	FTHD_PRINTF(sc, "attach complete\n");
}

static int
facetimehd_pci_detach(struct device *self, int flags)
{
	struct facetimehd_softc *sc = (struct facetimehd_softc *)self;

	fthd_bar1_unmap(sc);
	fthd_bar2_unmap(sc);

	if (sc->sc_mem_mapped) {
		bus_space_unmap(sc->sc_memt, sc->sc_memh, sc->sc_memsz);
		sc->sc_mem_mapped = 0;
	}

	return 0;
}

static uint32_t
fthd_rd4(struct facetimehd_softc *sc, bus_size_t off)
{
	uint32_t v;

	v = bus_space_read_4(sc->sc_memt, sc->sc_memh, off);
#if FTHD_LOG_MMIO
	FTHD_PRINTF(sc, "MMIO RD4 [0x%08lx] = 0x%08x\n", (unsigned long)off, v);
#endif
	return v;
}

static void
fthd_wr4(struct facetimehd_softc *sc, bus_size_t off, uint32_t v)
{
	bus_space_write_4(sc->sc_memt, sc->sc_memh, off, v);
#if FTHD_LOG_MMIO
	FTHD_PRINTF(sc, "MMIO WR4 [0x%08lx] = 0x%08x\n", (unsigned long)off, v);
#endif
}

static int
fthd_bar1_map(struct facetimehd_softc *sc)
{
	bus_addr_t base;
	bus_size_t size;
	int rv;

	if (sc->sc_bar1_mapped)
		return 0;

	rv = pci_mapreg_map(&sc->sc_pa, FTHD_BAR1,
	    PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT, 0,
	    &sc->sc_bar1t, &sc->sc_bar1h, &base, &size, FTHD_BAR1_MAP_MAX);
	if (rv != 0) {
		FTHD_PRINTF(sc, "BAR1: pci_mapreg_map failed (%d)\n", rv);
		return rv;
	}

	sc->sc_bar1base = base;
	sc->sc_bar1sz = size;
	sc->sc_bar1_mapped = 1;

	FTHD_PRINTF(sc, "BAR1 mapped: base=0x%lx size=0x%lx\n",
	    (unsigned long)sc->sc_bar1base, (unsigned long)sc->sc_bar1sz);

	return 0;
}

static void
fthd_bar1_unmap(struct facetimehd_softc *sc)
{
	if (!sc->sc_bar1_mapped)
		return;

	bus_space_unmap(sc->sc_bar1t, sc->sc_bar1h, sc->sc_bar1sz);
	sc->sc_bar1_mapped = 0;
}

static int
fthd_bar2_map(struct facetimehd_softc *sc)
{
	bus_addr_t base;
	bus_size_t size;
	int rv;

	if (sc->sc_bar2_mapped)
		return 0;

	rv = pci_mapreg_map(&sc->sc_pa, FTHD_BAR2,
	    PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT, 0,
	    &sc->sc_bar2t, &sc->sc_bar2h, &base, &size, FTHD_BAR2_MAP_MAX);
	if (rv != 0) {
		FTHD_PRINTF(sc, "BAR2: pci_mapreg_map failed (%d)\n", rv);
		return rv;
	}

	sc->sc_bar2base = base;
	sc->sc_bar2sz = size;
	sc->sc_bar2_mapped = 1;

	FTHD_PRINTF(sc, "BAR2 mapped: base=0x%lx size=0x%lx\n",
	    (unsigned long)sc->sc_bar2base, (unsigned long)sc->sc_bar2sz);

	return 0;
}

static void
fthd_bar2_unmap(struct facetimehd_softc *sc)
{
	if (!sc->sc_bar2_mapped)
		return;

	bus_space_unmap(sc->sc_bar2t, sc->sc_bar2h, sc->sc_bar2sz);
	sc->sc_bar2_mapped = 0;
}

static uint32_t
fthd_isp_rd4(struct facetimehd_softc *sc, bus_size_t off)
{
	if (!sc->sc_bar2_mapped) {
		FTHD_PRINTF(sc, "BAR2 RD4 while unmapped (off=0x%lx)\n",
		    (unsigned long)off);
		return 0xffffffff;
	}
	if (off >= sc->sc_bar2sz) {
		FTHD_PRINTF(sc, "BAR2 RD4 OOB (off=0x%lx sz=0x%lx)\n",
		    (unsigned long)off, (unsigned long)sc->sc_bar2sz);
		return 0xffffffff;
	}
	return bus_space_read_4(sc->sc_bar2t, sc->sc_bar2h, off);
}

static void
fthd_isp_wr4(struct facetimehd_softc *sc, bus_size_t off, uint32_t v)
{
	if (!sc->sc_bar2_mapped) {
		FTHD_PRINTF(sc, "BAR2 WR4 while unmapped (off=0x%lx v=0x%x)\n",
		    (unsigned long)off, v);
		return;
	}
	if (off >= sc->sc_bar2sz) {
		FTHD_PRINTF(sc, "BAR2 WR4 OOB (off=0x%lx sz=0x%lx)\n",
		    (unsigned long)off, (unsigned long)sc->sc_bar2sz);
		return;
	}
	bus_space_write_4(sc->sc_bar2t, sc->sc_bar2h, off, v);
}

static uint32_t
fthd_rd_mem(struct facetimehd_softc *sc, bus_size_t off)
{
	uint32_t v;

	if (!sc->sc_bar1_mapped) {
		FTHD_PRINTF(sc, "BAR1 RD4 while unmapped (off=0x%lx)\n",
		    (unsigned long)off);
		return 0xffffffff;
	}
	if (off >= sc->sc_bar1sz) {
		FTHD_PRINTF(sc, "BAR1 RD4 OOB (off=0x%lx sz=0x%lx)\n",
		    (unsigned long)off, (unsigned long)sc->sc_bar1sz);
		return 0xffffffff;
	}

	v = bus_space_read_4(sc->sc_bar1t, sc->sc_bar1h, off);
	return v;
}

static void
fthd_wr_mem(struct facetimehd_softc *sc, bus_size_t off, uint32_t v)
{
	if (!sc->sc_bar1_mapped) {
		FTHD_PRINTF(sc, "BAR1 WR4 while unmapped (off=0x%lx v=0x%x)\n",
		    (unsigned long)off, v);
		return;
	}
	if (off >= sc->sc_bar1sz) {
		FTHD_PRINTF(sc, "BAR1 WR4 OOB (off=0x%lx sz=0x%lx)\n",
		    (unsigned long)off, (unsigned long)sc->sc_bar1sz);
		return;
	}

	bus_space_write_4(sc->sc_bar1t, sc->sc_bar1h, off, v);
}

static void
fthd_pci_dump_state(struct facetimehd_softc *sc, const char *tag)
{
	pcireg_t cmdsts, pmcsr, lnk, dev;

	cmdsts = pci_conf_read(sc->sc_pc, sc->sc_tag, PCI_COMMAND_STATUS_REG);
	FTHD_PRINTF(sc, "%s: PCI cmdsts=0x%08x\n", tag, cmdsts);

	if (sc->sc_cap_pm >= 0) {
		pmcsr = pci_conf_read(sc->sc_pc, sc->sc_tag,
		    sc->sc_cap_pm + PCI_PMCSR);
		FTHD_PRINTF(sc, "%s: PMCSR=0x%04x\n", tag, pmcsr & 0xffff);
	}

	if (sc->sc_cap_pcie >= 0) {
		dev = pci_conf_read(sc->sc_pc, sc->sc_tag,
		    sc->sc_cap_pcie + PCI_PCIE_DCSR);
		FTHD_PRINTF(sc, "%s: DevCtl=0x%04x DevSta=0x%04x\n", tag,
		    dev & 0xffff, (dev >> 16) & 0xffff);

		lnk = pci_conf_read(sc->sc_pc, sc->sc_tag,
		    sc->sc_cap_pcie + PCI_PCIE_LCSR);
		FTHD_PRINTF(sc, "%s: LnkCtl=0x%04x LnkSta=0x%04x\n", tag,
		    lnk & 0xffff, (lnk >> 16) & 0xffff);
	}
}

static void
fthd_pll_dump_cmu(struct facetimehd_softc *sc, const char *tag, int n)
{
	uint32_t reg;
	uint16_t hi, lo;
	int i;

	for (i = 0; i < n; i++) {
		reg = fthd_rd4(sc, S2_PLL_CMU_STATUS);
		hi = (reg >> 16) & 0xffff;
		lo = reg & 0xffff;

		FTHD_PRINTF(sc, "%s: CMU_STATUS[%d]=0x%08x hi=0x%04x%s lo=0x%04x%s\n",
		    tag, i, reg,
		    hi, ((hi & 0x8000) != 0) ? "(L)" : "",
		    lo, ((lo & 0x8000) != 0) ? "(L)" : "");

		DELAY(10);
	}
}

static void
fthd_d0_snapshot(struct facetimehd_softc *sc)
{
	uint32_t v;

	FTHD_PRINTF(sc, "D0: snapshot begin\n");
	v = fthd_rd4(sc, FTHD_GLB_VERSION);
	FTHD_PRINTF(sc, "D0: GLB_VERSION   = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLB_REVISION);
	FTHD_PRINTF(sc, "D0: GLB_REVISION  = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLB_INT_STATUS);
	FTHD_PRINTF(sc, "D0: INT_STATUS    = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLB_INT_MASK);
	FTHD_PRINTF(sc, "D0: INT_MASK      = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLB_INT_RAW);
	FTHD_PRINTF(sc, "D0: INT_RAW       = 0x%08x\n", v);

	v = fthd_rd4(sc, FTHD_GLUE_D000);
	FTHD_PRINTF(sc, "D0: GLUE_D000     = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLUE_D120);
	FTHD_PRINTF(sc, "D0: GLUE_D120     = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLUE_D124);
	FTHD_PRINTF(sc, "D0: GLUE_D124     = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLUE_D128);
	FTHD_PRINTF(sc, "D0: GLUE_D128     = 0x%08x\n", v);
	v = fthd_rd4(sc, FTHD_GLUE_D12C);
	FTHD_PRINTF(sc, "D0: GLUE_D12C     = 0x%08x\n", v);

	v = fthd_rd4(sc, S2_PLL_REFCLK);
	FTHD_PRINTF(sc, "D0: S2_PLL_REFCLK = 0x%08x\n", v);

	FTHD_PRINTF(sc, "D0: snapshot end\n");
}

static int
fthd_d1_s2_pcie_link_init(struct facetimehd_softc *sc)
{
	uint32_t reg;

	FTHD_PRINTF(sc, "D1: pcie-link-init enter\n");

	fthd_pci_dump_state(sc, "D1: pre-d000");

	reg = fthd_rd4(sc, FTHD_GLUE_D000);
	FTHD_PRINTF(sc, "D1: GLUE_D000 before = 0x%08x\n", reg);
	fthd_wr4(sc, FTHD_GLUE_D000, reg | 0x10);
	reg = fthd_rd4(sc, FTHD_GLUE_D000);
	FTHD_PRINTF(sc, "D1: GLUE_D000 after  = 0x%08x\n", reg);
	fthd_pci_dump_state(sc, "D1: post-d000");

	/* Linux/patjak sequence */
	fthd_wr4(sc, FTHD_GLUE_D120, 0x00001804);
	fthd_wr4(sc, FTHD_GLUE_D124, 0x00ac5800);
	fthd_wr4(sc, FTHD_GLUE_D120, 0x00001804);

	reg = fthd_rd4(sc, FTHD_GLUE_D124);
	FTHD_PRINTF(sc, "D1: GLUE_D124 readback = 0x%08x\n", reg);
	fthd_pci_dump_state(sc, "D1: post-d124");
	if (reg != 0x00ac5800) {
		FTHD_PRINTF(sc, "D1: abort: GLUE_D124 mismatch (expected 0x00ac5800)\n");
		return EIO;
	}

	/* Remaining link init writes (patjak) */
	fthd_wr4(sc, FTHD_GLUE_D128, 0x00001f08);
	fthd_wr4(sc, FTHD_GLUE_D12C, 0x80008610);
	fthd_wr4(sc, FTHD_GLUE_D128, 0x00001608);
	fthd_wr4(sc, FTHD_GLUE_D12C, 0x8000fc00);
	fthd_wr4(sc, FTHD_GLUE_D128, 0x00001f08);
	fthd_wr4(sc, FTHD_GLUE_D12C, 0x80008610);
	fthd_wr4(sc, FTHD_GLUE_D128, 0x00001708);
	fthd_wr4(sc, FTHD_GLUE_D12C, 0x800005bf);

	FTHD_PRINTF(sc, "D1: pcie-link-init done\n");
	fthd_pci_dump_state(sc, "D1: pre-d000");
	return 0;
}

static int
fthd_d1_s2_pll_reset(struct facetimehd_softc *sc)
{
	FTHD_PRINTF(sc, "D1: pll-reset enter\n");

	fthd_wr4(sc, S2_PLL_CTRL_2C, 0x00000040);
	fthd_wr4(sc, S2_PLL_CTRL_2C, 0x00000000);
	fthd_wr4(sc, S2_PLL_CTRL_100, 0xbcbc1500);
	fthd_wr4(sc, S2_PLL_CTRL_14, 0x00000000);

	/* Linux: udelay(10000) => 10ms */
	DELAY(10000);

	fthd_wr4(sc, S2_PLL_CTRL_14, 0x00000003);

	FTHD_PRINTF(sc, "D1: pll-reset done\n");
	return 0;
}

static int
fthd_d2_s2_pll_init(struct facetimehd_softc *sc, uint32_t ddr_speed_mhz)
{
	uint32_t reg, r;
	int ref25, i;

	reg = fthd_rd4(sc, S2_PLL_REFCLK);
	ref25 = (reg & S2_PLL_REFCLK_25MHZ) ? 1 : 0;
	FTHD_PRINTF(sc, "D2: PLL init: REFCLK reg=0x%08x -> %sMHz\n", reg,
	    ref25 ? "25" : "24");

	if (ddr_speed_mhz != 450) {
		FTHD_PRINTF(sc,
		    "D2: PLL init: forcing ddr_speed=450MHz (requested %u)\n",
		    ddr_speed_mhz);
		ddr_speed_mhz = 450;
	}

	/* Linux/patjak 450MHz presets */
	if (ref25) {
		fthd_wr4(sc, S2_PLL_CTRL_510, 0x0048007d);
		fthd_wr4(sc, S2_PLL_CTRL_24,  0x19280904);
	} else {
		fthd_wr4(sc, S2_PLL_CTRL_20,  0x04b00000);
		fthd_wr4(sc, S2_PLL_CTRL_24,  0x14280904);
	}

	fthd_pll_dump_cmu(sc, "D2: before reset", 1);
	(void)fthd_d1_s2_pll_reset(sc);
	fthd_pll_dump_cmu(sc, "D2: after reset", 1);

	/* Quick sanity sampling: do we see any dynamic at all? */
	for (i = 0; i < 20; i++) {
		r = fthd_rd4(sc, S2_PLL_CMU_STATUS);
		FTHD_PRINTF(sc, "D2: poll[%d] CMU_STATUS=0x%08x\n", i, r);
		DELAY(1000);
	}

	fthd_pll_dump_cmu(sc, "D2: poll head", 16);

	FTHD_PRINTF(sc, "D2: PLL init: waiting LOCK (bit15 hi+lo == 1)\n");
	if (fthd_pll_wait_lock(sc, 10000, 10) != 0) {
		FTHD_PRINTF(sc,
		    "D2: PLL init: lock timeout (CMU_STATUS stuck?)\n");
		return EIO;
	}

	/* BYPASS like Linux */
	reg = fthd_rd4(sc, S2_PLL_STATUS_A8);
	fthd_wr4(sc, S2_PLL_STATUS_A8, reg | S2_PLL_BYPASS);
	DELAY(10000);
	reg = fthd_rd4(sc, S2_PLL_STATUS_A8);
	FTHD_PRINTF(sc, "D2: PLL init: STATUS_A8=0x%08x (bypass=%d)\n",
	    reg, (reg & S2_PLL_BYPASS) ? 1 : 0);

	return 0;
}

static int
fthd_d3_ddr_phy_soft_reset(struct facetimehd_softc *sc)
{
	uint32_t reg;
	uint32_t s2004_before, s2008_before, s2014_before, s2018_before;
	uint32_t s2004_after, s2008_after, s2014_after, s2018_after;
	int i;

	FTHD_PRINTF(sc, "D3: DDR PHY soft reset: enter\n");

	s2004_before = fthd_rd4(sc, S2_DDR_2004);
	s2008_before = fthd_rd4(sc, S2_DDR_2008);
	s2014_before = fthd_rd4(sc, S2_DDR_2014);
	s2018_before = fthd_rd4(sc, S2_DDR_STATUS_2018);
	FTHD_PRINTF(sc,
	    "D3: DDR baseline: 2004=%08x 2008=%08x 2014=%08x 2018=%08x\n",
	    s2004_before, s2008_before, s2014_before, s2018_before);

	/* Linux: write 0x281 to A8 */
	fthd_wr4(sc, S2_PLL_STATUS_A8, 0x00000281);
	(void)fthd_rd4(sc, S2_PLL_STATUS_A8);

	/* Linux: write 0xfffff to 0x9c; wait 10ms; write 0xffbff */
	fthd_wr4(sc, S2_PLL_CTRL_9C, 0x000fffff);
	DELAY(10000);
	fthd_wr4(sc, S2_PLL_CTRL_9C, 0x000ffbff);

	/* poll DDR busy clear */
	for (i = 0; i < 2000; i++) {
		reg = fthd_rd4(sc, S2_DDR_STATUS_2018);
		if ((reg & S2_DDR_STATUS_BUSY) == 0)
			break;
		DELAY(10);
	}
	FTHD_PRINTF(sc, "D3: DDR STATUS %s after %d us: 0x%08x\n",
	    (i == 2000) ? "timeout" : "ok", i * 10, reg);

	s2004_after = fthd_rd4(sc, S2_DDR_2004);
	s2008_after = fthd_rd4(sc, S2_DDR_2008);
	s2014_after = fthd_rd4(sc, S2_DDR_2014);
	s2018_after = fthd_rd4(sc, S2_DDR_STATUS_2018);
	FTHD_PRINTF(sc,
	    "D3: DDR after reset: 2004=%08x 2008=%08x 2014=%08x 2018=%08x\n",
	    s2004_after, s2008_after, s2014_after, s2018_after);

	FTHD_PRINTF(sc, "D3: DDR PHY soft reset: done\n");
	return 0;
}

static int
fthd_d4_ddr_preinit(struct facetimehd_softc *sc)
{
	FTHD_PRINTF(sc, "D4: ddr-preinit enter\n");

	fthd_wr4(sc, S2_DDR_REG_1100, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_1104, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_1108, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_110C, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_1110, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_1114, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_1118, 0x00000203);
	fthd_wr4(sc, S2_DDR_REG_111C, 0x00000203);

	FTHD_PRINTF(sc,
	    "D4: rb: 1100=%08x 1104=%08x 1108=%08x 110c=%08x\n",
	    fthd_rd4(sc, S2_DDR_REG_1100), fthd_rd4(sc, S2_DDR_REG_1104),
	    fthd_rd4(sc, S2_DDR_REG_1108), fthd_rd4(sc, S2_DDR_REG_110C));
	FTHD_PRINTF(sc,
	    "D4: rb: 1110=%08x 1114=%08x 1118=%08x 111c=%08x\n",
	    fthd_rd4(sc, S2_DDR_REG_1110), fthd_rd4(sc, S2_DDR_REG_1114),
	    fthd_rd4(sc, S2_DDR_REG_1118), fthd_rd4(sc, S2_DDR_REG_111C));

	FTHD_PRINTF(sc, "D4: ddr-preinit done\n");
	return 0;
}

static int
fthd_d1_pll_min(struct facetimehd_softc *sc)
{
	int rc;

	FTHD_PRINTF(sc, "D1: ENTER\n");

	rc = fthd_d1_s2_pcie_link_init(sc);
	if (rc != 0)
		return rc;

	rc = fthd_d1_s2_pll_reset(sc);
	if (rc != 0)
		return rc;

#if FTHD_D2_ENABLE
	rc = fthd_d2_s2_pll_init(sc, 450);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D3_ENABLE
	rc = fthd_d3_ddr_phy_soft_reset(sc);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D4_ENABLE
	rc = fthd_d4_ddr_preinit(sc);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D6_ENABLE
	rc = fthd_d6_ddr_controller_soc_init(sc);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D7_ENABLE
	rc = fthd_d7_bar1_sanity(sc);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D8_ENABLE
	fthd_d8_post_ddr_glue(sc);
#endif

#if FTHD_D9_ENABLE
	fthd_d9_isp_prepare(sc);
#endif

#if FTHD_D10_ENABLE
	rc = fthd_d10_isp_init(sc);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D11_ENABLE
	fthd_d11_irq_enable(sc);
#endif

#if FTHD_D12_ENABLE
	rc = fthd_d12_video_init(sc);
	if (rc != 0)
		return rc;
#endif

#if FTHD_D13_ENABLE
	rc = fthd_d13_start_stream(sc);
	if (rc != 0)
		return rc;
#endif

	FTHD_PRINTF(sc, "D1: complete\n");
	return 0;
}

static int
fthd_pll_wait_lock(struct facetimehd_softc *sc, int max_retries, int step_us)
{
	uint32_t reg;
	uint16_t hi, lo;
	int retries;

	for (retries = 0; retries <= max_retries; retries++) {
		reg = fthd_rd4(sc, S2_PLL_CMU_STATUS);

		hi = (reg >> 16) & 0xffff;
		lo = reg & 0xffff;

		if ((hi & 0x8000) != 0 && (lo & 0x8000) != 0) {
			if (retries != 0) {
				FTHD_PRINTF(sc,
				    "D2: PLL init: LOCK ok after %d us, "
				    "CMU_STATUS=0x%08x hi=0x%04x lo=0x%04x\n",
				    retries * step_us, reg, hi, lo);
			} else {
				FTHD_PRINTF(sc,
				    "D2: PLL init: LOCK already set, "
				    "CMU_STATUS=0x%08x hi=0x%04x lo=0x%04x\n",
				    reg, hi, lo);
			}
			return 0;
		}

		if (step_us != 0)
			DELAY(step_us);
	}

	reg = fthd_rd4(sc, S2_PLL_CMU_STATUS);
	hi = (reg >> 16) & 0xffff;
	lo = reg & 0xffff;

	FTHD_PRINTF(sc,
	    "D2: PLL init: LOCK timeout after %d us, "
	    "CMU_STATUS=0x%08x hi=0x%04x lo=0x%04x\n",
	    max_retries * step_us, reg, hi, lo);

	return ETIMEDOUT;
}

static int __unused
fthd_d7_bar1_sanity(struct facetimehd_softc *sc)
{
	uint32_t v;

	if (!sc->sc_bar1_mapped) {
		FTHD_PRINTF(sc, "D7: BAR1 not mapped; skipping\n");
		return 0;
	}

	v = fthd_rd_mem(sc, 0);
	FTHD_PRINTF(sc, "D7: BAR1 RD32[0x0]=0x%08x\n", v);

	if (FTHD_BAR1_TEST_ENABLE) {
		int rv = fthd_ddr_verify_mem(sc, 0, 128);
		if (rv != 0) {
			FTHD_PRINTF(sc, "D7: BAR1 memtest failed (%d)\n", rv);
			return EIO;
		}
		FTHD_PRINTF(sc, "D7: BAR1 memtest ok\n");
	}

	return 0;
}

static void __unused
fthd_d8_post_ddr_glue(struct facetimehd_softc *sc)
{
	FTHD_PRINTF(sc, "D8: post-ddr glue\n");
	fthd_wr4(sc, S2_D108, 0x00000008);
	fthd_wr4(sc, S2_D104, 0x0000000c);
	(void)fthd_rd4(sc, S2_D108);
	(void)fthd_rd4(sc, S2_D104);
}

static void __unused
fthd_d9_isp_prepare(struct facetimehd_softc *sc)
{
	int rv;

	FTHD_PRINTF(sc, "D9: isp prepare\n");

	rv = fthd_bar2_map(sc);
	if (rv != 0) {
		FTHD_PRINTF(sc, "D9: BAR2 map failed (%d)\n", rv);
		return;
	}

	fthd_isp_wr4(sc, ISP_REG_40004, 0);
	(void)fthd_isp_rd4(sc, ISP_REG_40004);
}

static int
fthd_ddr_status_busy_poll(struct facetimehd_softc *sc, int retries, int delay_us)
{
	uint32_t reg;
	int i;

	for (i = 0; i < retries; i++) {
		reg = fthd_rd4(sc, S2_DDR_STATUS_2018);
		if ((reg & S2_DDR_STATUS_BUSY) == 0)
			return 0;
		if (delay_us > 0)
			DELAY(delay_us);
	}

	FTHD_PRINTF(sc, "D6: DDR BUSY timeout (retries=%d delay_us=%d)\n",
	    retries, delay_us);
	return ETIMEDOUT;
}

static int
fthd_ddr_verify_mem(struct facetimehd_softc *sc, bus_size_t base, int count)
{
	uint32_t i, vexp, vgot;
	uint32_t seed, failed_bits;

	seed = 0x12345678;
	failed_bits = 0;

	for (i = 0; i < (uint32_t)count; i++) {
		seed = (seed * 1103515245 + 12345) & 0x7fffffff;
		fthd_wr_mem(sc, base + (i * 4), seed);
	}

	seed = 0x12345678;
	for (i = 0; i < (uint32_t)count; i++) {
		seed = (seed * 1103515245 + 12345) & 0x7fffffff;
		vexp = seed;
		vgot = fthd_rd_mem(sc, base + (i * 4));
		failed_bits |= (vexp ^ vgot);
	}

	if (failed_bits != 0) {
		FTHD_PRINTF(sc, "BAR1 memtest: failed_bits=0x%x\n", failed_bits);
		return EIO;
	}

	return 0;
}

static int __unused
fthd_d6_ddr_controller_soc_init(struct facetimehd_softc *sc)
{
	uint32_t reg, val;
	int i, rv;

	FTHD_PRINTF(sc, "D6: ddr-controller-soc-init enter\n");

	fthd_wr4(sc, S2_PLL_STATUS_A8, 0x00000281);
	(void)fthd_rd4(sc, S2_PLL_STATUS_A8);

	/* DDR PLL stage 1: 2444 lock (bit13) */
	fthd_wr4(sc, 0x2424, 0x00000040);
	fthd_wr4(sc, 0x2434, 0x00000040);
	fthd_wr4(sc, 0x2438, 0x10000000);
	fthd_wr4(sc, 0x2424, 0x00000004);
	fthd_wr4(sc, 0x2430, 0x01f37291);

	for (i = 0; i <= 10000; i++) {
		reg = fthd_rd4(sc, 0x2444);
		if (reg & (1U << 13))
			break;
		DELAY(10);
	}
	if (i > 10000) {
		FTHD_PRINTF(sc, "D6: ERROR: DDR PLL stage1 lock timeout (2444=0x%x)\n",
		    reg);
		return ETIMEDOUT;
	}
	FTHD_PRINTF(sc, "D6: DDR PLL stage1 locked after %d us (2444=0x%x)\n",
	    i * 10, reg);

	/* DDR PLL stage 2: 241c lock (bit10) */
	fthd_wr4(sc, 0x2430, 0x01f37205);

	for (i = 0; i <= 10000; i++) {
		reg = fthd_rd4(sc, 0x241c);
		if (reg & (1U << 10))
			break;
		DELAY(10);
	}
	if (i > 10000) {
		FTHD_PRINTF(sc, "D6: ERROR: DDR PLL stage2 lock timeout (241c=0x%x)\n",
		    reg);
		return ETIMEDOUT;
	}
	FTHD_PRINTF(sc, "D6: DDR PLL stage2 locked after %d us (241c=0x%x)\n",
	    i * 10, reg);

	DELAY(10000);

	/* DDR40 PHY PLL divider/config and lock */
	val = 0x00000810;
	reg = fthd_rd4(sc, 0x281c);
	reg &= 0xffffc700;
	val |= reg;
	fthd_wr4(sc, 0x281c, val);

	reg = fthd_rd4(sc, 0x2814);
	reg &= 0xfffffffd;
	fthd_wr4(sc, 0x2814, reg);

	for (i = 0; i < 100; i++) {
		reg = fthd_rd4(sc, 0x2810);
		if (reg & 0x1)
			break;
		DELAY(1);
	}
	if (i >= 100) {
		FTHD_PRINTF(sc, "D6: ERROR: DDR40 PHY PLL lock timeout (2810=0x%x)\n",
		    reg);
		return ETIMEDOUT;
	}
	FTHD_PRINTF(sc, "D6: DDR40 PHY PLL locked after %d us (2810=0x%x)\n",
	    i, reg);

	/* VDL calibration */
	fthd_wr4(sc, 0x2848, 0x00000000);
	fthd_wr4(sc, 0x2848, 0x00000103);

	for (i = 0; i < 100; i++) {
		reg = fthd_rd4(sc, 0x284c);
		if (reg & 0x1)
			break;
		DELAY(1);
	}
	if ((reg & 0x1) == 0) {
		FTHD_PRINTF(sc, "D6: ERROR: VDL cal timeout (284c=0x%x)\n", reg);
		return ETIMEDOUT;
	}
	if ((reg & 0x2) == 0) {
		FTHD_PRINTF(sc, "D6: WARNING: VDL cal done but lock not set (284c=0x%x)\n",
		    reg);
	}
	FTHD_PRINTF(sc, "D6: VDL cal done after %d us (284c=0x%x)\n", i, reg);

	/* Basic DRAM window config */
	fthd_wr4(sc, 0x3208, 0x1fffffff);
	fthd_wr4(sc, 0x3200, 0x00001040);

	/* Rewrite mode registers */
	fthd_wr4(sc, S2_DDR_2014, 0x17003000);
	(void)fthd_ddr_status_busy_poll(sc, 500, 5);
	fthd_wr4(sc, S2_DDR_2014, 0x00000003);
	(void)fthd_ddr_status_busy_poll(sc, 500, 5);
	fthd_wr4(sc, S2_DDR_2014, 0x00000001);
	(void)fthd_ddr_status_busy_poll(sc, 500, 5);
	fthd_wr4(sc, S2_DDR_2014, 0x17003000);
	(void)fthd_ddr_status_busy_poll(sc, 500, 5);

	/* STRAP control and wait valid */
	fthd_wr4(sc, 0x281c, 0x00000c10);
	fthd_wr4(sc, 0x2814, 0x00000010);

	fthd_wr4(sc, 0x28b0, 0x02159518);
	fthd_wr4(sc, 0x28b4, 0x00108307);
	fthd_wr4(sc, 0x28b0, 0x02159559);

	for (i = 0; i < 10000; i++) {
		reg = fthd_rd4(sc, 0x28b8);
		if (reg & 0x1)
			break;
		DELAY(10);
	}
	if (i >= 10000) {
		FTHD_PRINTF(sc, "D6: ERROR: STRAP valid timeout (28b8=0x%x)\n",
		    reg);
		return ETIMEDOUT;
	}
	FTHD_PRINTF(sc, "D6: STRAP valid after %d us (28b8=0x%x)\n",
	    i * 10, reg);

	rv = fthd_bar1_map(sc);
	if (rv != 0)
		return rv;

	if (FTHD_BAR1_TEST_ENABLE) {
		FTHD_PRINTF(sc, "BAR1: memtest begin\n");
		rv = fthd_ddr_verify_mem(sc, 0, 128);
		if (rv != 0)
			FTHD_PRINTF(sc, "BAR1: memtest FAILED (%d)\n", rv);
		else
			FTHD_PRINTF(sc, "BAR1: memtest ok\n");
	}

	FTHD_PRINTF(sc, "D6: ddr-controller-soc-init done\n");
	return 0;
}

static void
fthd_d11_irq_enable(struct facetimehd_softc *sc)
{
	uint32_t v;

	FTHD_PRINTF(sc, "D11: irq enable enter\n");

	/*
	 * На этом этапе мы не знаем ещё “правильную” маску для всех событий.
	 * Поэтому включаем только группу wake/doorbell (0xf0), как минимум.
	 */
	fthd_isp_wr4(sc, ISP_IRQ_CLEAR, 0xffffffff);
	fthd_isp_wr4(sc, ISP_IRQ_ENABLE, FTHD_ISP_IRQ_ENABLE_MASK);
	v = fthd_isp_rd4(sc, ISP_IRQ_ENABLE);

	FTHD_PRINTF(sc, "D11: ISP_IRQ_ENABLE=0x%08x\n", v);
	FTHD_PRINTF(sc, "D11: irq enable done\n");
}

static int
fthd_d12_video_init(struct facetimehd_softc *sc)
{
	FTHD_PRINTF(sc, "D12: video init (stub)\n");

	/*
	 * Здесь будут:
	 *  - создание/инициализация ringbuf очередей
	 *  - формат кадра/размеры
	 *  - базовые параметры сенсора/ISP pipeline
	 *
	 * Пока оставляем как маркер стадии.
	 */
	return 0;
}

static int
fthd_d13_start_stream(struct facetimehd_softc *sc)
{
	FTHD_PRINTF(sc, "D13: start streaming (stub)\n");

	/*
	 * Здесь будет:
	 *  - команда FW на старт capture
	 *  - обработка interrupt-driven потока
	 *  - передача кадров в userspace (video(4)/uvideo(4) или своё устройство)
	 *
	 * Пока только маркер.
	 */
	return 0;
}

static void
fthd_s2_memcpy_toio32(struct facetimehd_softc *sc, bus_size_t off,
    const void *src, size_t len)
{
	const uint8_t *p = src;
	uint32_t v;
	size_t i;

	/*
	 * Важно: мы НЕ делаем BAR1 reads (они у тебя вешают систему).
	 * Только posted writes.
	 */
	for (i = 0; i + 4 <= len; i += 4) {
		memcpy(&v, p + i, sizeof(v));
		fthd_wr_mem(sc, off + i, v);
	}

	/* хвост <4 байт */
	if (i < len) {
		v = 0;
		memcpy(&v, p + i, len - i);
		fthd_wr_mem(sc, off + i, v);
	}
}

static int
fthd_isp_load_firmware_bar1(struct facetimehd_softc *sc,
    size_t *fw_sizep, size_t *fw_alignedp)
{
	static const char * const names[] = {
	"facetimehd/bcm1570.bin",
	"facetimehd/firmware.bin",
	"facetimehd.bin",
	"facetimehd",
	};

	u_char *fw;
	size_t fwsize, i;
	size_t aligned;
	int rv;

	if (!sc->sc_bar1_mapped) {
		FTHD_PRINTF(sc, "D10: BAR1 not mapped, cannot load firmware\n");
		return ENXIO;
	}

	fw = NULL;
	fwsize = 0;
	rv = ENOENT;

	for (i = 0; i < nitems(names); i++) {
	fw = NULL;
	fwsize = 0;
	
	if (fwsize > sc->sc_bar1sz) {
	FTHD_PRINTF(sc, "D10: firmware too large for BAR1 map (%lu > %lu)\n",
	    (unsigned long)fwsize, (unsigned long)sc->sc_bar1sz);
	free(fw, M_DEVBUF, fwsize);
	return EFBIG;
	}	

	rv = loadfirmware(names[i], &fw, &fwsize);
	if (rv == EIO && fwsize == 0) {
	/*
	 * dev/firmload.c возвращает EIO только когда rootvp не готов.
	 * Значит, мы слишком рано в autoconf.
	 */
	fthd_defer_d10(sc);
	return EIO;
	}	
	FTHD_PRINTF(sc, "D10: loadfirmware(\"%s\") -> %d size=%lu\n",
	    names[i], rv, (unsigned long)fwsize);
	FTHD_PRINTF(sc, "D10: firmware \"%s\" size=%lu\n",
	    names[i], (unsigned long)fwsize);
	if (rv == 0 && fw != NULL && fwsize != 0)
		break;
	}

	if (rv != 0 || fw == NULL || fwsize == 0) {
	FTHD_PRINTF(sc, "D10: loadfirmware failed (%d)\n", rv);
	return rv;
	}

	if (fwsize > FTHD_FW_MAX) {
		FTHD_PRINTF(sc, "D10: firmware too large (%lu > %u)\n",
		    (unsigned long)fwsize, FTHD_FW_MAX);
		free(fw, M_DEVBUF, fwsize);
		return EFBIG;
	}

	aligned = (fwsize + (FTHD_FW_ALIGN - 1)) & ~(FTHD_FW_ALIGN - 1);

	/* Copy to BAR1 (write-only, no BAR1 reads). */
	
	FTHD_PRINTF(sc, "D10: BAR1 write probe begin\n");
	fthd_s2_memcpy_toio32(sc, 0, fw, 16);
	FTHD_PRINTF(sc, "D10: BAR1 write probe ok\n");

	size_t off, chunk;

	for (off = 0; off < fwsize; off += chunk) {
		chunk = fwsize - off;
		if (chunk > 0x10000)
			chunk = 0x10000;

		fthd_s2_memcpy_toio32(sc, off, fw + off, chunk);

		if ((off & 0x3ffff) == 0) {
			FTHD_PRINTF(sc, "D10: fw copy progress %lu/%lu\n",
		   	 (unsigned long)off, (unsigned long)fwsize);
		}
	}
	FTHD_PRINTF(sc, "D10: fw copy done\n");

	free(fw, M_DEVBUF, fwsize);

	if (fw_sizep != NULL)
		*fw_sizep = fwsize;
	if (fw_alignedp != NULL)
		*fw_alignedp = aligned;

	return 0;
}

/*
 * Попытка включить питание ISP через ACPI метод CMPE(1), как в Linux.
 * На этом этапе я НЕ могу гарантировать наличие корректного OpenBSD ACPI API
 * для вызова метода на PCI device handle в твоём дереве, поэтому делаю
 * “безопасную заглушку”: лог + успех.
 *
 * Следующий шаг (если firmware load не поможет): ты дашь подсказку,
 * как у тебя в дереве OpenBSD уже дергаются AML методы (acpi_eval/aml_eval),
 * и я подключу реальный вызов CMPE.
 */

static int __unused
fthd_isp_acpi_cmpe(struct facetimehd_softc *sc, int on)
{
#if NACPI > 0
	struct aml_value arg;

	if (sc->sc_acpi == NULL || sc->sc_devnode == NULL) {
		FTHD_PRINTF(sc, "D10: ACPI node unavailable, skip CMPE\n");
		return ENXIO;
	}

	memset(&arg, 0, sizeof(arg));
	arg.type = AML_OBJTYPE_INTEGER;
	arg.v_integer = on ? 1 : 0;

	if (aml_evalname(sc->sc_acpi, sc->sc_devnode, "CMPE", 1, &arg, NULL)) {
		FTHD_PRINTF(sc, "D10: CMPE(%d) failed\n", on);
		return EIO;
	}

	FTHD_PRINTF(sc, "D10: CMPE(%d) ok\n", on);
	return 0;
#else
	(void)sc;
	(void)on;
	return ENXIO;
#endif
}

static int
fthd_d10_isp_init(struct facetimehd_softc *sc)
{
	uint32_t reg, num_channels, queue_size;
	size_t fwsize, fwaligned;
	int i, retries, rv;

	FTHD_PRINTF(sc, "D10: isp_init enter\n");

	/*
	 * BAR2 должен быть уже замаплен в D9; делаем идемпотентно.
	 */
	rv = fthd_bar2_map(sc);
	if (rv != 0) {
		FTHD_PRINTF(sc, "D10: BAR2 map failed (%d)\n", rv);
		return rv;
	}

	/*
	 * 1) Загрузить firmware в BAR1 (как Linux isp_load_firmware()).
	 *    Это критично для “wake”.
	 */
	fwsize = 0;
	fwaligned = 0;
	
	rv = fthd_isp_load_firmware_bar1(sc, &fwsize, &fwaligned);
	if (rv == EIO) {
		fthd_defer_d10(sc);
		/* отложили через mountroot hook */
		return 0;
	}
	if (rv != 0) {
		FTHD_PRINTF(sc, "D10: firmware load failed (%d)\n", rv);
		return rv;
	}	


	#if NACPI > 0
		(void)fthd_isp_acpi_cmpe(sc, 1);
	#endif
	
		delay(20000);	/* 20ms как Linux */

	/*
	 * 2) Питание через ACPI CMPE(1) — пока stub, но оставляем точку.
	 */

	/*
	 * 3) Сброс регистров/очередей как в Linux isp_init().
	 */
	fthd_isp_wr4(sc, ISP_FW_CHAN_CTRL, 0);
	fthd_isp_wr4(sc, ISP_FW_QUEUE_CTRL, 0);
	fthd_isp_wr4(sc, ISP_FW_SIZE, 0);
	fthd_isp_wr4(sc, ISP_FW_HEAP_SIZE, 0);
	fthd_isp_wr4(sc, ISP_FW_HEAP_ADDR, 0);
	fthd_isp_wr4(sc, ISP_FW_HEAP_SIZE2, 0);
	fthd_isp_wr4(sc, ISP_REG_C3018, 0);
	fthd_isp_wr4(sc, ISP_REG_C301C, 0);

	fthd_isp_wr4(sc, ISP_IRQ_CLEAR, 0xffffffff);

	for (i = ISP_FW_CHAN_START; i <= ISP_FW_CHAN_END; i += 8) {
		fthd_isp_wr4(sc, i, 0xffffffff);
		fthd_isp_wr4(sc, i + 4, 0);
	}

	/*
	 * 4) Старт firmware.
	 */
	fthd_isp_wr4(sc, ISP_REG_40008, 0x80000000);
	fthd_isp_wr4(sc, ISP_REG_40004, 0x00000001);

	/*
	 * 5) Ждём wake.
	 */
	for (retries = 0; retries < FTHD_ISP_WAKE_RETRIES; retries++) {
		reg = fthd_isp_rd4(sc, ISP_IRQ_STATUS);
		if ((reg & 0x000000f0) != 0)
			break;
		delay(FTHD_ISP_WAKE_DELAY_US);
	}

	if (retries >= FTHD_ISP_WAKE_RETRIES) {
		FTHD_PRINTF(sc,
		    "D10: ISP wake failed (IRQ_STATUS=0x%08x, fw=%lu aligned=%lu)\n",
		    fthd_isp_rd4(sc, ISP_IRQ_STATUS),
		    (unsigned long)fwsize, (unsigned long)fwaligned);
		return EIO;
	}

	FTHD_PRINTF(sc, "D10: ISP woke after %d ms (IRQ_STATUS=0x%08x)\n",
	    retries * (FTHD_ISP_WAKE_DELAY_US / 1000),
	    fthd_isp_rd4(sc, ISP_IRQ_STATUS));

	fthd_isp_wr4(sc, ISP_IRQ_CLEAR, 0xffffffff);

	num_channels = fthd_isp_rd4(sc, ISP_FW_CHAN_CTRL);
	queue_size = fthd_isp_rd4(sc, ISP_FW_QUEUE_CTRL) + 1;

	FTHD_PRINTF(sc, "D10: IPC channels=%u queue_size=%u\n",
	    num_channels, queue_size);

	if (num_channels > 32) {
		FTHD_PRINTF(sc, "D10: too many IPC channels (%u)\n",
		    num_channels);
		return EIO;
	}

	FTHD_PRINTF(sc, "D10: isp_init done\n");
	return 0;
}

static void
fthd_defer_d10(struct facetimehd_softc *sc)
{
	if (sc->sc_deferred_d10)
		return;
	sc->sc_deferred_d10 = 1;

	config_mountroot(&sc->sc_dev, fthd_mountroot);
	FTHD_PRINTF(sc, "D10: deferring until mountroot\n");
}

static void
fthd_mountroot(struct device *self)
{
	struct facetimehd_softc *sc = (struct facetimehd_softc *)self;
	int rv;

	FTHD_PRINTF(sc, "D10: mountroot callback\n");

	rv = fthd_d10_isp_init(sc);
	if (rv != 0)
		FTHD_PRINTF(sc, "D10: deferred isp_init failed (%d)\n", rv);
}
