/* SPDX-License-Identifier: GPL-2.0-only */
/* Broadcom BCM1570 FaceTime HD for OpenBSD video(4), Version READS3, flags 0x67.
 * OpenBSD adaptation by Foxlib, modified 2026-12-14. See PROVENANCE.md.
 * Based on Linux facetimehd (https://github.com/patjak/facetimehd).
 * Upstream notices for the corresponding work:
 * Copyright (C) 2014 Patrik Jakobsson (patrik.r.jakobsson@gmail.com)
 * Copyright (C) 2015 Sven Schnelle <svens@stackframe.org>
 * PCIe setup follows fthd_hw_s2_init_pcie_link() in fthd_hw.c.
 */

#include <sys/param.h>
#include <sys/time.h>
#include <sys/proc.h>
#include <sys/kthread.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/device.h>
#include <sys/errno.h>
#include <sys/malloc.h>
#include <sys/videoio.h>
#include <sys/uio.h>
#include <sys/fcntl.h>
#include <sys/vnode.h>
#include <sys/mman.h>
#include <dev/video_if.h>
#include <sys/refcnt.h>
#include <uvm/uvm.h>
#include <uvm/uvm_device.h>

#include <machine/bus.h>
#include <machine/cpu.h>
#include <machine/cpufunc.h>
#include <machine/intr.h>
#include <sys/mutex.h>
#include <dev/pci/pcireg.h>
#include <dev/pci/pcivar.h>
#include <dev/acpi/acpireg.h>
#include <dev/acpi/acpivar.h>
#include <dev/acpi/acpidev.h>
#include <dev/acpi/amltypes.h>
#include <dev/acpi/dsdt.h>

/* LAT67 measures the existing expression exactly once; no new device IO,
 * waits, yields or logging. Hash identifies #expr in the supplied stage map. */
static uint32_t
fthd_lat67_hash(const char *s)
{
 uint32_t h=2166136261U;
 while(*s){h^=(unsigned char)*s++;h*=16777619U;}
 return h;
}
#define FTHD_CAM3_INT(sc, expr) __extension__ ({ \
 uint64_t fthd67_seq=fthd_lat67_stage((sc),#expr); \
 int fthd67_rv; \
 fthd67_rv=(expr); \
 if(fthd67_seq)fthd_lat64_end(fthd67_seq,fthd67_rv); \
 if(!fthd67_rv)fthd67_rv=fthd_cold72_pause((sc),2,fthd_lat67_hash(#expr)); \
 fthd67_rv; \
})
#define FTHD_CAM3_VOID(sc, expr) do { \
 uint64_t fthd67_seq=fthd_lat67_stage((sc),#expr); \
 (expr); \
 if(fthd67_seq)fthd_lat64_end(fthd67_seq,0); \
} while(0)

#define FTHD_VENDOR_ID	0x14e4
#define FTHD_PRODUCT_ID	0x1570
#define FTHD_BAR0	0x10
#define FTHD_BAR0_LIMIT	0x10000
#define FTHD125_LIMIT 0x2000000U /* Second-session DDR quarantine budget32MiB. */

/* Firmware SHM records 5 and 6 with sensor config 0, including centered 360p. */
#define FTHD_CONFIG0_SHM_BYTES (1280U * 720U * 2U)

struct fthd_profile {
	uint32_t width, height;
};
static const struct fthd_profile fthd_profiles[] = {{1280, 720}, {640, 360}};

/* Private live snapshot ABI: 8 u32 words, then one1280x720 YUYV frame. */
struct fthd_live111 {
 uint32_t hdr[8];
 uint8_t pixels[1843200];
};

struct fthd_channel39 {
	uint32_t offset, size, type, source, index;
};

struct fthd_shm_record43 {
	uint32_t base, payload, end, entry, request, tag;
	int reserved, prepared, published;
};

struct fthd_term50 {
 uint32_t entry, words[3];
};

struct fthd_cmd55_record {
 uint32_t base, end, entry;
 int attempted, reserved, published, completed;
};

struct fthd_dma85_probe;
/* STAGE138: process-context diagnostics only; no IRQ-owned fields. */
struct fthd_ack138_stats {
 unsigned int active,wait_seen,waits,done,errors,immediate,fast,slow;
 unsigned int polls,sleeps,samples,pending_samples,pending_waits,clock_bad;
 uint32_t status_or;
 uint64_t total_ns,max_ns;
 unsigned int bins[8];
};

/* Process-owned ACK wait context; ISR still owns only IRQ136 event state. */
struct fthd_ack139_state {
 uint32_t entry,address,seen;
 unsigned int active,windows,irqs,ready,timeouts,errors,unclassified;
};

#define FTHD176_ROWS 8192
#ifdef FTHD_OWNER182
#define FTHD181_SLEEP_WORDS 59
#define FTHD176_WORDS 99
#define FTHD181_ABI 11
#else
#define FTHD181_SLEEP_WORDS 7
#define FTHD176_WORDS 47
#define FTHD181_ABI 6
#endif
#ifdef FTHD_SCHED180
int fthd_msleep179(const volatile void *, struct mutex *, int,
    const char *, uint64_t, uint64_t *);
#endif

struct facetimehd_softc {
	struct device sc_dev; /* autoconf requires offset zero */
 /* Per-open setting, outside the engine restore range starting at sc_dmat. */
 unsigned int sc_capture_fps;
 unsigned int sc_capture_config;
 bus_dma_tag_t sc_dmat;
 uint32_t sc_cam4_bootbars[6];
 unsigned int sc_cam4_saved;
 unsigned int sc_cam5_link_attempted;
 int sc_cam5_link_error;
 uint32_t sc_cam5_d000_before,sc_cam5_d000_after;
 unsigned int sc_cam6_ddr_attempted,sc_cam6_ddr_complete,sc_cam6_ddr_stage;
 int sc_cam6_ddr_error;
 unsigned int sc_cam7_mem_attempted,sc_cam7_mem_complete;
 int sc_cam7_mem_error;
 unsigned int sc_cam8_fw_attempted,sc_cam8_fw_complete,sc_cam8_fw_active;
 unsigned int sc_cam8_fw_stage,sc_cam8_fw_bytes,sc_cam8_fw_verified;
 int sc_cam8_fw_error;
 unsigned int sc_cam9_attempted,sc_cam9_complete,sc_cam9_active,sc_cam9_stage;
 unsigned int sc_cam9_bytes,sc_cam9_preverified,sc_cam9_postverified;
 int sc_cam9_error;
 unsigned int sc_cam10_prep_attempted,sc_cam10_prep_complete,sc_cam10_start_attempted,sc_cam10_start_complete;
 unsigned int sc_cam10_active,sc_cam10_status,sc_cam10_enable,sc_cam10_control;
 int sc_cam10_prep_error,sc_cam10_start_error;
 unsigned int sc_cam11_attempted,sc_cam11_complete,sc_cam11_active,sc_cam11_read_count;
 unsigned int sc_cam11_raw[3],sc_cam11_ack_attempted;int sc_cam11_error;
 unsigned int sc_cam12_attempted,sc_cam12_complete,sc_cam12_active,sc_cam12_stage,sc_cam12_args_attempted;
 uint64_t sc_cam12_required;int sc_cam12_error;
 unsigned int sc_cam13_reply_attempted,sc_cam13_reply_complete,sc_cam13_reply_count,sc_cam13_reply_raw[7];
 unsigned int sc_cam13_bell_attempted,sc_cam13_bell_complete,sc_cam13_active,sc_cam13_status;
 int sc_cam13_reply_error,sc_cam13_bell_error;
 unsigned int sc_cam14_active,sc_cam14_phase,sc_cam14_done,sc_cam14_attempted,sc_cam14_complete,sc_cam14_magic;
 int sc_cam14_error,sc_cam14_errors[5];
 unsigned int sc_cam15_active,sc_cam15_phase,sc_cam15_done,sc_cam15_attempted,sc_cam15_complete;
 unsigned int sc_cam15_next[2][3],sc_cam15_stable,sc_cam15_ready;
 int sc_cam15_error,sc_cam15_errors[4];
 unsigned int sc_cam16_active,sc_cam16_phase,sc_cam16_done,sc_cam16_attempted,sc_cam16_complete;
 unsigned int sc_cam16_next[2][2][3],sc_cam16_stable[2],sc_cam16_ready[2];
 int sc_cam16_error,sc_cam16_errors[6];
 unsigned int sc_cam17_active,sc_cam17_phase,sc_cam17_done,sc_cam17_attempted,sc_cam17_complete,sc_cam17_step;
 unsigned int sc_cam17_clear_attempted,sc_cam17_clear_done;
 int sc_cam17_error,sc_cam17_errors[6],sc_cam17_clear_error;
 unsigned int sc_cam18_seed_attempted,sc_cam18_seed_done,sc_cam18_seed_active;
 int sc_cam18_seed_error;
 uint32_t sc_cam18_profile[2][8];
 unsigned int sc_cam19_active,sc_cam19_attempted,sc_cam19_done,sc_cam19_count;
 int sc_cam19_error;uint32_t sc_cam19_seed[2],sc_cam19_history[10][9];
 uint32_t sc_cam19_pte_ok[2],sc_cam19_cmd[2];
 uint32_t sc_cam54_status[32];
 uint32_t sc_native54_status[32];
 uint32_t sc_reopen54_status[32];
 struct facetimehd_softc *sc_boot54,*sc_park54;
 uint32_t sc_recover54_status[64];
 uint32_t sc_mmap54_status[64];
 uint32_t sc_reclaim54_status[64];
 enum { FTHD_SNAP_IDLE, FTHD_SNAP_ARMED, FTHD_SNAP_FAILED } sc_first54_snap;
 uint32_t sc_first54_status[64];
 uint32_t sc_pm54_status[64];
 uint32_t sc_repeat54_status[64];
 uint32_t sc_meta54_status[32];
 struct fthd_dma85_probe *sc_repeat54_dma;
 struct fthd_live111 *sc_repeat54_live;
 void *sc_repeat54_maps[2],*sc_repeat54_kvas[2];
 uint32_t sc_cam34_status[96];uint8_t *sc_cam34_copy[2];
 uint32_t sc_cam33_status[32];
 uint32_t sc_cam32_status[192];uint64_t sc_cam32_stop_ns;
 uint32_t sc_cam31_status[24];
 uint32_t sc_cam30_status[576];unsigned int sc_cam30_active,sc_cam30_attempted,sc_cam30_done;
 uint32_t sc_cam29_status[464];unsigned int sc_cam29_active,sc_cam29_mask;
 unsigned int sc_cam28_attempted,sc_cam28_mode,sc_cam28_writes;
 int sc_cam28_error;uint32_t sc_cam28_before,sc_cam28_after,sc_cam28_target,sc_cam28_cap2,sc_cam28_rootctl2;
 unsigned int sc_cam27_selected,sc_cam27_mode,sc_cam27_line,sc_cam27_features;
 int sc_cam27_error;
 unsigned int sc_cam27_pre[2],sc_cam27_post[2],sc_cam27_prelines[2],sc_cam27_postlines[2],sc_cam27_pending[2];
 unsigned int sc_cam26_base,sc_cam26_selected;
 unsigned int sc_cam20_mode,sc_cam20_selected;uint32_t sc_cam20_link[3];
 unsigned int sc_cam23_prepare_attempted,sc_cam23_prepared,sc_cam23_prepare_active;
 unsigned int sc_cam23_next,sc_cam23_read_active;int sc_cam23_prepare_error,sc_cam23_read_error;
 uint32_t sc_cam23_rows[157][4];
 uint32_t sc_cam23_status[16+157*4];
 uint32_t sc_cam24_meta[8],sc_cam24_events[128][144];
 unsigned int sc_cam25_attempted,sc_cam25_ready,sc_cam25_armed,sc_cam25_read_attempted,sc_cam25_copied,sc_cam25_guard_changed,sc_cam25_stable;
 unsigned int sc_cam25_cursor,sc_cam25_progress;
 int sc_cam25_error;uint32_t sc_cam25_profile[2][8],sc_cam25_hostbefore[2][8],sc_cam25_status[64];
 int sc_dma85_attempted;
 struct fthd_dma85_probe *sc_dma86;
 struct fthd_dma85_probe *sc_dma355_prepared;
 int sc_dma86_ready;
 int sc_s2_clear87_attempted, sc_s2_clear87_done;
 int sc_s2_map87_attempted, sc_s2_map87_exposed, sc_s2_map87_done;
 int sc_dma87_synced;
 int sc_capture88_attempted, sc_start88_published, sc_start88_completed;
 unsigned int sc_buf88_published[2], sc_buf88_returned[2], sc_buf88_nonzero[2];
 unsigned int sc_service88_count, sc_shm88_count, sc_freed88;
 unsigned int sc_reused127; /* Original records4..6, at most once in session2. */
 uint32_t sc_cmd128_base,sc_cmd128_op[8];
 unsigned int sc_cmd128_state[8]; /* 0=unused,1=claimed/in-flight,2=validated response. */
 unsigned int sc_cmd128_active,sc_cmd128_published,sc_cmd128_completed,sc_cmd128_reuses;
 unsigned int sc_irq94_reads, sc_irq94_acks;
 uint32_t sc_irq94_seen;
 uint32_t sc_irq95_last;
 unsigned int sc_irq95_changes;
 int sc_capture96_timeout, sc_debug96_attempted;
 unsigned int sc_debug96_phase, sc_debug96_terminal;
 struct fthd_cmd55_record sc_debug96[2];
 unsigned int sc_post97_s2, sc_post97_isp;
 int sc_aspm98_attempted, sc_aspm98_done;
 unsigned int sc_aspm98_writes;
 pcitag_t sc_aspm98_root;
 pcireg_t sc_aspm98_ctl[2], sc_aspm98_before[2];
 int sc_aspm100_ready, sc_aspm100_attempted, sc_aspm100_done;
 unsigned int sc_aspm100_writes;
 pcireg_t sc_aspm100_before[2];
 int sc_service101_active;
 int sc_requeue108_attempted;
 int sc_requeue108_active;
 unsigned int sc_requeue108_returned;
 int sc_requeue108_published[2];
 struct fthd_live111 *sc_live111;
 uint64_t sc_time113[1026]; /* ABI2,count,1024 host-observation uptime ns. */
 uint64_t sc_trace114[8178]; /* ABI4,count,1022 independent publication records. */
 struct device *sc_video119_child;
 int sc_video119_open;
 void *sc_pool145[4];
 unsigned int sc_pool145_count;
 int sc_pool145_triple_reclaimed;
 int sc_pool145_busy;
 unsigned int sc_retired_serial[4]; /* restart history; owns no memory */
 unsigned int sc_pool146_retired_count,sc_pool146_exposed;
 unsigned int sc_queue147[4],sc_queue147_head,sc_queue147_count,sc_queue147_mask;
 unsigned int sc_done149[4],sc_done149_seq[4];
 uint64_t sc_dma173_us;
 uint64_t sc_dma173_count;
 /* Diagnostic only. IRQ timestamp is protected by sc_probe135_mtx. */
 uint64_t sc_irq174_ns;
 uint64_t sc_wait174_start,sc_wait174_end,sc_wait174_irq;
 unsigned int sc_wait174_kind,sc_wait174_pending;
 uint64_t sc_first174_ns,sc_submit174_ns;
 unsigned int sc_buffer174,sc_cookie174;
 /* One accumulator for the interval between consecutive ready T2H reads. */
 uint64_t sc_service175_n,sc_service175_first,sc_service175_last;
 uint64_t sc_busy175_n,sc_busy175_first,sc_busy175_last;
 uint64_t sc_read175_prev,sc_read175_max,sc_read175_max_end;
 unsigned int sc_busy175_context,sc_ready175_context,sc_slot175;
 uint64_t sc_wake176_prepare; /* IRQ writer and wait reader hold probe135 mutex. */
 uint64_t sc_wait176_prepare,sc_wait176_sleep,sc_wait176_resume;
 unsigned int sc_wait176_sleeps,sc_wait176_rc;
 uint64_t sc_pause176_begin,sc_pause176_end,sc_pause176_n;
 unsigned int sc_pause176_kind;
 uint64_t sc_wait179[FTHD181_SLEEP_WORDS];
 uint64_t sc_trace176[3+FTHD176_WORDS*FTHD176_ROWS];
 uint64_t sc_done162_us[4],sc_last162_us; /* CPU-copy-ready CLOCK_MONOTONIC */
 unsigned int sc_done149_head,sc_done149_count,sc_done149_mask,sc_diag149_sequence;
 int sc_mmap151_mode;
 int sc_mmap154_eof,sc_mmap154_error;
#ifdef FTHD_VM158
 unsigned int sc_refault158_hits,sc_refault158_closed,sc_refault158_slot,sc_refault158_page;
#endif
#ifdef FTHD_VM157
 /* Legacy restart receipts count retired serials cleared at rearm. */
 unsigned int sc_vm157_reclaims,sc_vm157_freed,sc_vm157_busy;
 uint64_t sc_vm157_bytes;
#endif
 int sc_stream152_started,sc_stream152_stopping;
 unsigned int sc_dq153_generation,sc_dq153_busy,sc_dq153_waits,sc_dq153_signals;
 unsigned int sc_dq153_cancels,sc_dq153_completed,sc_dq153_eagain;
 unsigned int sc_mmap151_source,sc_mmap151_published,sc_mmap151_skipped,sc_mmap151_zeroed;
 int sc_mmap151_error;
 uint64_t sc_pending122_ns[2];
 int sc_stream122; /* Native stream until stop; private control stays bounded. */
 int sc_boundary123_probe,sc_boundary123_reported,sc_boundary123_error;
 unsigned int sc_session124;
 uint32_t sc_cookie_base204; /* First cookie of the current restart epoch. */
 unsigned int sc_h2tstart129;
 unsigned int sc_worker133,sc_pause133_site,sc_pauses133[5],sc_wakes133;
 unsigned int sc_waits133a,sc_immediate133a,sc_fast133a,sc_slow133a,sc_polls133a;
 unsigned int sc_windows133b,sc_hits133b,sc_polls133b,sc_sleeps133b;
 void *sc_ih134;unsigned int sc_attempt134;
 struct fthd_ack138_stats sc_ack138;
 struct fthd_ack139_state sc_ack139;
 struct mutex sc_probe135_mtx;
 unsigned int sc_irq136_active,sc_irq136_seq,sc_irq136_windows,sc_irq136_irqs,sc_irq136_seen;
 unsigned int sc_irq136_ready,sc_irq136_timeouts,sc_irq136_sleeps,sc_irq136_early,sc_irq136_preirq;
 int sc_irq136_error;
 unsigned int sc_probe135_tried,sc_probe135_armed,sc_probe135_closed;
 unsigned int sc_probe135_delivered,sc_probe135_timeout,sc_probe135_early,sc_probe135_bad;
 uint64_t sc_probe135_start,sc_probe135_elapsed;
 int sc_probe135_error;
 pci_chipset_tag_t sc_probe135_pc;pcitag_t sc_probe135_tag;
 bus_space_tag_t sc_probe135_ispt;bus_space_handle_t sc_probe135_isph;
 uint32_t sc_probe135_pending,sc_probe135_cmd,sc_probe135_tail_pending,sc_probe135_tail_cmd;

 unsigned int sc_pending131; /* Requested epoch; current epoch stays intact until worker audit. */
 int sc_restart124_attempted,sc_cancel124,sc_hide124_tail;
 uint32_t sc_desc124[2];
 uint8_t *sc_export124_saved[2];
 int sc_video120_active,sc_video120_busy;
 unsigned int sc_video120_delivered;
 /* Last MMAP session preceding a chain of pool-free reads. */
 unsigned int sc_read_mmap_parent;
 /* Pool-free hardware restarts in the cold MMAP sequence. */
 unsigned int sc_read_epochs;
 /* Native READ sessions preceding the very first MMAP pool. */
 unsigned int sc_read_prefix;
 int sc_single116;
 unsigned int sc_stop118_requested,sc_stop118_observed;
 unsigned int sc_stop118_cutoff,sc_stop118_returns,sc_stop118_drained;
 uint32_t sc_cookie116[2],sc_slot116[64];
 unsigned int sc_submit116[2],sc_done116[2];
 uint64_t sc_ready116[2];
 struct fthd_live111 *sc_queue112[8];
 unsigned int sc_queue112_ready,sc_queue112_head,sc_queue112_count;
 unsigned int sc_queue112_produced,sc_queue112_acked,sc_queue112_dropped;
 int sc_run110_registered;
 int sc_run110_state;
 int sc_run110_error;
 int sc_run110_initial;
 unsigned int sc_series109_round;
 unsigned int sc_series109_h2t_wraps;
 unsigned int sc_series109_t2h_wraps;
 int sc_stop107_attempted;
 unsigned int sc_stop107_completed;
 int sc_irq102_on, sc_irq102_masked, sc_irq102_touched, sc_irq102_disable_attempted;
 int sc_irq102_disable_ok;
 unsigned int sc_irq102_samples, sc_irq102_src_intx, sc_irq102_src_nointx, sc_irq102_intx_nosrc, sc_irq102_prints;
 pcireg_t sc_irq102_cfg90_seen;
 unsigned int sc_service101_calls, sc_service101_shm;
 unsigned int sc_link99_samples;
 const char *sc_link99_previous, *sc_link99_first, *sc_link99_from;
 pcireg_t sc_link99_first_raw[2];
 uint32_t sc_shm88_next;
 struct fthd_shm_record43 sc_shm88[8];
	bus_space_tag_t sc_memt;
	bus_space_handle_t sc_memh;
	bus_size_t sc_memsz;
	int sc_mapped;
	uint32_t sc_vdl_step;
	bus_space_tag_t sc_fwt;
	bus_space_handle_t sc_fwh;
	bus_size_t sc_fwsz;
	int sc_fw_mapped;
	int sc_fw_pending;
	pci_chipset_tag_t sc_pc;
	pcitag_t sc_tag;
	bus_space_tag_t sc_ispt;
	bus_space_handle_t sc_isph;
	bus_size_t sc_ispsz;
	int sc_isp_mapped;
	int sc_isp_started;
	uint32_t sc_queue_bytes;
	uint32_t sc_heap_bytes;
	bus_size_t sc_args_offset;
	bus_size_t sc_heap_offset;
	unsigned int sc_reply_differences;
	uint32_t sc_num_channels;
	uint32_t sc_table_offset;
	struct fthd_channel39 sc_channels[7];
	int sc_channels_valid;
	int sc_shm_plan_valid;
	int sc_shm_prepared;
	int sc_shm_reply_started, sc_shm_published, sc_shm_outstanding;
	uint32_t sc_shm_entry, sc_shm_request, sc_shm_tag;
	uint32_t sc_shm_base, sc_shm_payload, sc_shm_end;
	struct fthd_shm_record43 sc_shm_records[4];
	struct fthd_shm_record43 sc_shm75e;
	struct fthd_shm_record43 sc_shm79f;
	struct fthd_shm_record43 sc_shm80g;
	int sc_shm80g_attempted;
	int sc_shm79f_attempted;
	int sc_shm75e_attempted;
	unsigned int sc_shm_record_count;
	int sc_shm_second_attempted;
	int sc_shm_second_reply_started;
	int sc_shm_third_attempted;
	int sc_shm_third_reply_started;
	int sc_shm_fourth_attempted;
	int sc_shm_fourth_reply_started;
	struct fthd_term50 sc_term[64];
	/* Per-device scratch: keep bounded terminal text off the kernel stack. */
	uint8_t sc_term_data[512];
	char sc_term_escaped[2049];
	unsigned int sc_term_start, sc_term_count;
	int sc_term_attempted, sc_term_valid, sc_term_reply_started;
	uint32_t sc_io_base, sc_io_entry, sc_io_index;
	int sc_io_attempted, sc_io_reserved, sc_io_prepared;
	int sc_io_send_attempted, sc_io_published, sc_io_completed;
	struct fthd_cmd55_record sc_cmd55[2];
	uint32_t sc_config55[8];
	struct fthd_cmd55_record sc_chinfo57;
	int sc_chinfo_prepared;
	uint32_t sc_sensorid0, sc_sensorid1, sc_sensor_count;
	int sc_cal_attempted, sc_cal_reserved, sc_cal_prepared;
	uint32_t sc_cal_base, sc_cal_end, sc_cal_length;
	struct fthd_cmd55_record sc_setfile59;
	struct fthd_cmd55_record sc_cam61[2];
	struct fthd_cmd55_record sc_selectcrop63[2];
	struct fthd_cmd55_record sc_output65[2];
	struct fthd_cmd55_record sc_batch69[4];
	struct fthd_cmd55_record sc_batch73[4];
	struct fthd_cmd55_record sc_prestart84[11];
	uint32_t sc_cam_payload61[24];
 struct facetimehd_softc *sc_auto55_old;
 enum { AUTO55_IDLE, AUTO55_QUIESCED, AUTO55_SUSPENDED, AUTO55_RESUMED } sc_auto55_pm;
 unsigned int sc_auto55_cycles;
 int sc_auto55_reset_pending;
 struct fthd_dma85_probe *sc_auto55_spare_dma;
 struct fthd_live111 *sc_auto55_spare_live, *sc_auto55_spare_queue[8];
 uint32_t sc_auto55_status[64];
 enum { CLOSED58_IDLE, CLOSED58_QUIESCED, CLOSED58_SUSPENDED,
     CLOSED58_RESUMED } sc_closed58_phase;
 int sc_closed58_reset_pending;
 struct facetimehd_softc *sc_active56_engine,*sc_active56_front,*sc_active56_irq;
 unsigned int sc_active56_page_count;
 void *sc_active56_pages[4];
 uint32_t sc_active56_status[64];
 struct fthd_dma85_probe *sc_reuse57_dma;
 struct fthd_live111 *sc_reuse57_live,*sc_reuse57_queue[8];
 uint32_t sc_repeat57_status[64];
 uint32_t sc_open58_status[64];
 uint32_t sc_io59_status[64];

#ifdef FTHD_START61
 uint32_t sc_start61_status[64];
 unsigned int sc_start61_serial[4];
#endif
	uint32_t sc_cam_sizes[2];
};
static unsigned int
fthd_config(const struct facetimehd_softc *sc)
{
	if (sc->sc_active56_front)
		sc = sc->sc_active56_front;
	return sc->sc_capture_config;
}

static const struct fthd_profile *
fthd_profile(const struct facetimehd_softc *sc)
{
	return &fthd_profiles[fthd_config(sc)];
}

static unsigned int
fthd_frame_bytes(const struct facetimehd_softc *sc)
{
	const struct fthd_profile *p = fthd_profile(sc);
	return 2 * p->width * p->height;
}

/* Reject a softc layout incompatible with autoconf device pointers. */
typedef char fthd_device_at_offset_zero[
    __builtin_offsetof(struct facetimehd_softc, sc_dev) == 0 ? 1 : -1];

int facetimehd_match(struct device *, void *, void *);
void facetimehd_attach(struct device *, struct device *, void *);
int facetimehd_detach(struct device *, int);
static int fthd_s2_link(struct facetimehd_softc *);
static int fthd_ddr_preinit(struct facetimehd_softc *);
static int fthd_ctrl9c_prepare(struct facetimehd_softc *);
static int fthd_a8_experiment(struct facetimehd_softc *);
static int fthd_ddr_pll_initial(struct facetimehd_softc *);
static int fthd_ddr_straps(struct facetimehd_softc *);
static int fthd_vdl_calibrate(struct facetimehd_softc *);
static int fthd_vdl_override(struct facetimehd_softc *);
static int fthd_vtt_setup(struct facetimehd_softc *);
static int fthd_phy_prepare(struct facetimehd_softc *);
static int fthd_ddr_first_command(struct facetimehd_softc *);
static int fthd_ddr_config(struct facetimehd_softc *);
static int fthd_ddr_modes(struct facetimehd_softc *);
static int fthd_ddr_final(struct facetimehd_softc *);
static int fthd_ddr_test(struct facetimehd_softc *, struct pci_attach_args *);
static int fthd_ddr_extended(struct facetimehd_softc *, struct pci_attach_args *);
static int fthd_ddr_sparse(struct facetimehd_softc *, struct pci_attach_args *);
static int fthd_isp_prepare(struct facetimehd_softc *, struct pci_attach_args *);
static int fthd_fw_schedule(struct facetimehd_softc *, struct pci_attach_args *);
static void fthd_fw_mountroot(struct device *);
static void fthd_run110(struct device *);
static void fthd_worker132(void *);
static int fthd_first132(struct facetimehd_softc *);
static int fthd_queue132(struct facetimehd_softc *, unsigned int, int);
static int fthd_stamp162(uint64_t *);
static void fthd_push112(struct facetimehd_softc *);
static void fthd_camera151(struct facetimehd_softc *);
static uint64_t fthd_clock116(void);
static uint64_t fthd_lat64_begin(struct facetimehd_softc *,unsigned int,uint32_t,uint64_t);
static int fthd_cold72_pause(struct facetimehd_softc *,unsigned int,uint32_t);
static void fthd_lat64_end(uint64_t,int);
static uint64_t fthd_lat67_stage(struct facetimehd_softc *,const char *);
static int fthd_control110(int *, u_int, void *, size_t *, void *, size_t);
static int fthd_cmpe24(struct facetimehd_softc *);
static int fthd_pm25(struct facetimehd_softc *);
static int fthd_power92(struct facetimehd_softc *);
static int fthd_cam31_late(struct facetimehd_softc *);
static int fthd_isp26_map(struct facetimehd_softc *, struct pci_attach_args *);
static int fthd_isp26_prepare(struct facetimehd_softc *);
static int fthd_isp27_start(struct facetimehd_softc *);
static int fthd_isp28_params(struct facetimehd_softc *);
static int fthd_isp29_layout(struct facetimehd_softc *);
static int fthd_ddr31_test(struct facetimehd_softc *);
static int fthd_args32(struct facetimehd_softc *);
static int fthd_reply33(struct facetimehd_softc *);
static int fthd_second34(struct facetimehd_softc *);
static int fthd_channels35(struct facetimehd_softc *);
static int fthd_channels36(struct facetimehd_softc *);
static int fthd_magic38(struct facetimehd_softc *);
static int fthd_snapshot39(struct facetimehd_softc *);
static int fthd_snapshot49(struct facetimehd_softc *);
static int fthd_terminal50(struct facetimehd_softc *);
static int fthd_terminal51(struct facetimehd_softc *);
static int fthd_ioprep52(struct facetimehd_softc *);
static int fthd_iostart54(struct facetimehd_softc *);
static int fthd_cmd55(struct facetimehd_softc *, unsigned int);
static int fthd_chinfo57(struct facetimehd_softc *, unsigned int);
static int fthd_calibration58(struct facetimehd_softc *);
static int fthd_setfile59(struct facetimehd_softc *);
static int fthd_prestart84(struct facetimehd_softc *, unsigned int);
static void fthd_diag75d(struct facetimehd_softc *, const char *);
static int fthd_batch73(struct facetimehd_softc *, unsigned int);
static int fthd_batch69(struct facetimehd_softc *, unsigned int);
static int fthd_output65(struct facetimehd_softc *, unsigned int);
static int fthd_selectcrop63(struct facetimehd_softc *, unsigned int);
static int fthd_camconfig61(struct facetimehd_softc *, unsigned int);
static int fthd_shmplan40(struct facetimehd_softc *);
static int fthd_shmprep41(struct facetimehd_softc *);
static int fthd_shmreply42(struct facetimehd_softc *);
static int fthd_shmsecond43(struct facetimehd_softc *);
static int fthd_shmreply44(struct facetimehd_softc *);
static int fthd_shmthird45(struct facetimehd_softc *);
static int fthd_shmreply46(struct facetimehd_softc *);
static int fthd_shmfourth47(struct facetimehd_softc *);
static int fthd_shmreply48(struct facetimehd_softc *);
static int fthd_shmcheck41(struct facetimehd_softc *, const char *);
static int fthd_rings37(struct facetimehd_softc *, const uint32_t *, const uint32_t *);
static int fthd_s2_pll_reset(struct facetimehd_softc *);
static int fthd_s2_pll_observe(struct facetimehd_softc *, int);
static int fthd_pll_params_read(struct facetimehd_softc *, const char *, int);
static void fthd_pll_snapshot(struct facetimehd_softc *, const char *);
static void fthd_pll_write(struct facetimehd_softc *, bus_size_t, uint32_t);
static void fthd_s2_write(struct facetimehd_softc *, bus_size_t, uint32_t);

static int fthd_dma85(struct facetimehd_softc *);
static int fthd_s2_clear87(struct facetimehd_softc *);
static int fthd_s2_map87(struct facetimehd_softc *);
static int fthd_capture88(struct facetimehd_softc *);
static int fthd_cam54_prepare(struct facetimehd_softc *);
static int fthd_s2_prepare54(struct facetimehd_softc *);
static int fthd_native54_prepare(struct facetimehd_softc *);
static int fthd_first54_gate(struct facetimehd_softc *,unsigned int);
static int fthd_pm54_context(struct facetimehd_softc *,unsigned int);
static int fthd_first54_streamon(struct facetimehd_softc *);
static int fthd_native54_late(struct facetimehd_softc *);
static int fthd_reopen54_check(struct facetimehd_softc *, unsigned int);
static void fthd_recover54_boot(struct facetimehd_softc *);
static int fthd_recover54_open(struct facetimehd_softc *);
static void fthd_snapshot89(struct facetimehd_softc *);
static int fthd_debug96(struct facetimehd_softc *);
static void fthd_snapshot105(struct facetimehd_softc *);
static int fthd_stop107(struct facetimehd_softc *);
static int fthd_requeue108(struct facetimehd_softc *);
static int fthd_ack94(struct facetimehd_softc *);
static int fthd_irq102_enable(struct facetimehd_softc *);
static void fthd_count133a(unsigned int *);
static int fthd_irq102_fenced(struct facetimehd_softc *, pcireg_t *);
static int fthd_route134(struct facetimehd_softc *, struct pci_attach_args *);
static int fthd_irq102_disable(struct facetimehd_softc *, const char *);
static int fthd_service88(struct facetimehd_softc *);

static int facetimehd_activate55(struct device *,int);
#ifdef FTHD_ACTIVE56
static void fthd_active56_fail(struct facetimehd_softc *,int);
static int fthd_active56_paused(struct facetimehd_softc *);
static int fthd_active56_front(struct facetimehd_softc *);
static int fthd_active56_gate(struct facetimehd_softc *);
static int fthd_active56_stop(struct facetimehd_softc *);
static int fthd_active56_activate(struct device *,int);
static struct facetimehd_softc *fthd_active56_irq(struct facetimehd_softc *);
static void fthd_active56_push(struct facetimehd_softc *);
static void fthd_active56_complete(struct facetimehd_softc *,int);
static int fthd_active56_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);
#ifdef FTHD_ACTIVE57
static int fthd_repeat57_cache(struct facetimehd_softc *);
static int fthd_repeat57_gate(struct facetimehd_softc *);
static int fthd_repeat57_snapshots(struct facetimehd_softc *);
static int fthd_repeat57_dma(struct facetimehd_softc *);
static void fthd_repeat57_finished(struct facetimehd_softc *);
static int fthd_repeat57_reset(struct facetimehd_softc *);
static int fthd_repeat57_quiesce(struct facetimehd_softc *);
static int fthd_repeat57_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);
#ifdef FTHD_REOPEN58
static int fthd_open58_engine_idle(struct facetimehd_softc *,int);
static int fthd_open58_admit(struct facetimehd_softc *,int *);
static int fthd_open58_engine_gate(struct facetimehd_softc *,unsigned int);
static int fthd_open58_streamon(struct facetimehd_softc *);
static void fthd_open58_close(struct facetimehd_softc *);
static int fthd_open58_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);
#endif
#ifdef FTHD_SHORT63
static int fthd_short63_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);
#endif
#ifdef FTHD_START61
static int fthd_start61_source(struct facetimehd_softc *);
static int fthd_start61_retained(struct facetimehd_softc *);
static int fthd_start61_audit(struct facetimehd_softc *);
static int fthd_start61_release(struct facetimehd_softc *);
static int fthd_start61_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);
#endif
#ifdef FTHD_IO59
static int fthd_io59_streamoff(struct facetimehd_softc *);
static int fthd_io59_rearm(struct facetimehd_softc *);
static void fthd_io59_reqzero(struct facetimehd_softc *);
static void fthd_io59_closed(struct facetimehd_softc *);
static int fthd_io59_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);

#endif
#endif
#endif

static int fthd_auto55_open(struct facetimehd_softc *);
static int fthd_auto55_context(struct facetimehd_softc *,unsigned int);
static int fthd_auto55_validate(struct facetimehd_softc *,unsigned int,int);
static int fthd_auto55_status(struct facetimehd_softc *,void *,size_t *,void *,size_t);

struct cfattach facetimehd_ca = {
	sizeof(struct facetimehd_softc), facetimehd_match,
	facetimehd_attach, facetimehd_detach, facetimehd_activate55
};

struct cfdriver facetimehd_cd = {
	NULL, "facetimehd", DV_DULL
};

/* STAGE97: mirror Linux fthd_hw_pci_post after S2/ISP register writes.
 * The config transaction is an experiment, not a proven hardware fix.
 * DDR writes do not use this wrapper. Existing MMIO barriers are retained.
 */
static void
fthd_reg97_write(struct facetimehd_softc *sc, int isp,
    bus_space_tag_t tag, bus_space_handle_t handle, bus_size_t off,
    uint32_t value)
{
 bus_space_write_4(tag, handle, off, value);
 if (sc->sc_dev.dv_cfdata->cf_flags >= 96) {
  pci_conf_write(sc->sc_pc, sc->sc_tag, 0, 0x12345678);
  if (isp) {if(sc->sc_post97_isp!=0xffffffffU)sc->sc_post97_isp++;}
  else {if(sc->sc_post97_s2!=0xffffffffU)sc->sc_post97_s2++;}
 }
}

/* STAGE98: deliberately platform-specific experiment, not a generic ASPM API.
 * Verified link: camera 5:0:0 (14e4:1570), root port 0:28:3 (8086:8c16).
 * Disable child first, then parent. Config DWORD writes put zero in the
 * Link Status half (W1C bits), preserving unrelated Link Control bits.
 */
/* Read-only boundary observations. Sequential reads are not atomic.
 * The first mismatch and preceding checkpoint survive dmesg truncation.
 * Phase arguments must have static lifetime (all call sites use literals).
 */
static void
fthd_link99(struct facetimehd_softc *sc, const char *phase)
{
 pcireg_t a, b;
 int mismatch;
 if ((sc->sc_dev.dv_cfdata->cf_flags != 98 && sc->sc_dev.dv_cfdata->cf_flags != 99 && sc->sc_dev.dv_cfdata->cf_flags != 100 && sc->sc_dev.dv_cfdata->cf_flags != 101 && sc->sc_dev.dv_cfdata->cf_flags != 102 && sc->sc_dev.dv_cfdata->cf_flags != 103) || !sc->sc_aspm98_done)
  return;
 a = pci_conf_read(sc->sc_pc, sc->sc_tag, 0xbc);
 b = pci_conf_read(sc->sc_pc, sc->sc_aspm98_root, 0x50);
 mismatch = a == 0xffffffff || b == 0xffffffff ||
     (a & 0xffff) != sc->sc_aspm98_ctl[0] ||
     (b & 0xffff) != sc->sc_aspm98_ctl[1];
 sc->sc_link99_samples++;

 if (mismatch && sc->sc_link99_first == NULL) {
  sc->sc_link99_first = phase;
  sc->sc_link99_from = sc->sc_link99_previous;
  sc->sc_link99_first_raw[0] = a;
  sc->sc_link99_first_raw[1] = b;
 }
 sc->sc_link99_previous = phase;
}

static int
fthd_aspm98_check(struct facetimehd_softc *sc, const char *phase)
{
 pcireg_t a, b;
 if (!sc->sc_aspm98_done) return EIO;
 a=pci_conf_read(sc->sc_pc,sc->sc_tag,0xbc);
 b=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x50);

 if (a==0xffffffff || b==0xffffffff || (a&0xffff)!=sc->sc_aspm98_ctl[0] ||
     (b&0xffff)!=sc->sc_aspm98_ctl[1]) {
  return EIO;
 }
 return 0;
}

static int
fthd_aspm98(struct facetimehd_softc *sc)
{
 pcitag_t tags[2];
 pcireg_t id, hdr, busreg, v, before[2], after;
 int bus,dev,fn,caps[2],i;

 if ((sc->sc_dev.dv_cfdata->cf_flags!=97 && sc->sc_dev.dv_cfdata->cf_flags!=98 && sc->sc_dev.dv_cfdata->cf_flags!=99 && sc->sc_dev.dv_cfdata->cf_flags!=100 && sc->sc_dev.dv_cfdata->cf_flags!=101 && sc->sc_dev.dv_cfdata->cf_flags!=102 && sc->sc_dev.dv_cfdata->cf_flags!=103) || sc->sc_aspm98_attempted) goto fail;
 sc->sc_aspm98_attempted=1;
 pci_decompose_tag(sc->sc_pc,sc->sc_tag,&bus,&dev,&fn);

 if(bus!=5 || dev!=0 || fn!=0) goto fail;
 tags[0]=sc->sc_tag;
 tags[1]=pci_make_tag(sc->sc_pc,0,28,3);
 sc->sc_aspm98_root=tags[1];

 id=pci_conf_read(sc->sc_pc,tags[0],0);
 hdr=pci_conf_read(sc->sc_pc,tags[0],0x0c);
 v=pci_conf_read(sc->sc_pc,tags[0],8);
 if(id!=0x157014e4 || (hdr&0x00ff0000)!=0 || (v>>8)!=0x048000) goto fail;

 id=pci_conf_read(sc->sc_pc,tags[1],0);
 hdr=pci_conf_read(sc->sc_pc,tags[1],0x0c);
 v=pci_conf_read(sc->sc_pc,tags[1],8);
 if(id!=0x8c168086 || (hdr&0x007f0000)!=0x00010000 || (v>>16)!=0x0604) goto fail;

 busreg=pci_conf_read(sc->sc_pc,tags[1],0x18);
 if((busreg&0x00ffffff)!=0x00050500) goto fail;
 /* Validate BOTH ends completely before the first mutation. */
 for(i=0;i<2;i++) {

  if(!pci_get_capability(sc->sc_pc,tags[i],0x10,&caps[i],NULL) ||
      caps[i]!=(i?0x40:0xac)) goto fail;
  hdr=pci_conf_read(sc->sc_pc,tags[i],caps[i]);

  if((hdr&0xff)!=0x10 || ((hdr>>16)&0xf)!=2 ||
      ((hdr>>20)&0xf)!=(i?4U:0U)) goto fail;
  before[i]=pci_conf_read(sc->sc_pc,tags[i],caps[i]+0x10);
  sc->sc_aspm98_before[i]=before[i];

  if(before[i]==0xffffffff || (before[i]&0x30) ||
      (before[i]&0x08000000) || !(before[i]&0x03f00000) ||
      !(before[i]&0x000f0000)) goto fail;
  sc->sc_aspm98_ctl[i]=(before[i]&0xffff)&~0x0103U;
 }

 for(i=0;i<2;i++) {
  /* Do not overwrite control changes between the preflight and write. */
  v=pci_conf_read(sc->sc_pc,tags[i],caps[i]+0x10);

  if(v==0xffffffff || (v&0xffff)!=(before[i]&0xffff)) goto fail;
  if((v&0xffff)!=sc->sc_aspm98_ctl[i]) {
   pci_conf_write(sc->sc_pc,tags[i],caps[i]+0x10,sc->sc_aspm98_ctl[i]);
   sc->sc_aspm98_writes++;
  }
  after=pci_conf_read(sc->sc_pc,tags[i],caps[i]+0x10);

  if(after==0xffffffff || (after&0xffff)!=sc->sc_aspm98_ctl[i]) goto fail;
 }
 sc->sc_aspm98_done=1;
 if(fthd_aspm98_check(sc,"before-S2")!=0) return EIO;

 return 0;
fail:
 return EIO;
}

static int
fthd_aspm100(struct facetimehd_softc *sc)
{
 pcitag_t tags[2];
 pcireg_t id, hdr, busreg, v, before[2], after;
 int bus,dev,fn,caps[2],i;
 const char *why="profile or repeated attempt";
 if ((sc->sc_dev.dv_cfdata->cf_flags!=99 && sc->sc_dev.dv_cfdata->cf_flags!=100 && sc->sc_dev.dv_cfdata->cf_flags!=101 && sc->sc_dev.dv_cfdata->cf_flags!=102 && sc->sc_dev.dv_cfdata->cf_flags!=103) || !sc->sc_aspm98_done || !sc->sc_aspm100_ready || sc->sc_isp_started || sc->sc_aspm100_attempted) goto fail;
 sc->sc_aspm100_attempted=1;
 pci_decompose_tag(sc->sc_pc,sc->sc_tag,&bus,&dev,&fn);
 why="unexpected endpoint BDF";
 if(bus!=5 || dev!=0 || fn!=0) goto fail;
 tags[0]=sc->sc_tag;
 tags[1]=pci_make_tag(sc->sc_pc,0,28,3);
 sc->sc_aspm98_root=tags[1];
 why="endpoint identity/class/header mismatch";
 id=pci_conf_read(sc->sc_pc,tags[0],0);
 hdr=pci_conf_read(sc->sc_pc,tags[0],0x0c);
 v=pci_conf_read(sc->sc_pc,tags[0],8);
 if(id!=0x157014e4 || (hdr&0x00ff0000)!=0 || (v>>8)!=0x048000) goto fail;
 why="root port identity/class/header mismatch";
 id=pci_conf_read(sc->sc_pc,tags[1],0);
 hdr=pci_conf_read(sc->sc_pc,tags[1],0x0c);
 v=pci_conf_read(sc->sc_pc,tags[1],8);
 if(id!=0x8c168086 || (hdr&0x007f0000)!=0x00010000 || (v>>16)!=0x0604) goto fail;
 why="root port bus window mismatch";
 busreg=pci_conf_read(sc->sc_pc,tags[1],0x18);
 if((busreg&0x00ffffff)!=0x00050500) goto fail;
 /* Validate BOTH ends completely before the first mutation. */
 for(i=0;i<2;i++) {
  why="PCIe capability absent or relocated";
  if(!pci_get_capability(sc->sc_pc,tags[i],0x10,&caps[i],NULL) ||
      caps[i]!=(i?0x40:0xac)) goto fail;
  hdr=pci_conf_read(sc->sc_pc,tags[i],caps[i]);
  why="unexpected PCIe capability version/type";
  if((hdr&0xff)!=0x10 || ((hdr>>16)&0xf)!=2 ||
      ((hdr>>20)&0xf)!=(i?4U:0U)) goto fail;
  before[i]=pci_conf_read(sc->sc_pc,tags[i],caps[i]+0x10);
  sc->sc_aspm100_before[i]=before[i];

  why="link inaccessible, disabled, or retraining";
  if(before[i]==0xffffffff || (before[i]&0x30) ||
      (before[i]&0x08000000) || !(before[i]&0x03f00000) ||
      !(before[i]&0x000f0000)) goto fail;
  sc->sc_aspm98_ctl[i]=(before[i]&0xffff)&~0x0103U;
 }

 for(i=0;i<2;i++) {
  /* Do not overwrite control changes between the preflight and write. */
  v=pci_conf_read(sc->sc_pc,tags[i],caps[i]+0x10);
  why="Link Control changed before write";
  if(v==0xffffffff || (v&0xffff)!=(before[i]&0xffff)) goto fail;
  if((v&0xffff)!=sc->sc_aspm98_ctl[i]) {
   pci_conf_write(sc->sc_pc,tags[i],caps[i]+0x10,sc->sc_aspm98_ctl[i]);
   sc->sc_aspm100_writes++;
  }
  after=pci_conf_read(sc->sc_pc,tags[i],caps[i]+0x10);

  why="Link Control readback mismatch";
  if(after==0xffffffff || (after&0xffff)!=sc->sc_aspm98_ctl[i]) goto fail;
 }
 sc->sc_aspm100_done=1;
 if(fthd_aspm98_check(sc,"after-CMPE-disable")!=0) return EIO;

 return 0;
fail:
 printf("%s: ASPM setup failed: %s writes=%u; no retry/restore; cold shutdown required\n", sc->sc_dev.dv_xname, why, sc->sc_aspm100_writes);
 return EIO;
}

int
facetimehd_match(struct device *parent, void *match, void *aux)
{
	struct pci_attach_args *pa = aux;

	return PCI_VENDOR(pa->pa_id) == FTHD_VENDOR_ID &&
	    PCI_PRODUCT(pa->pa_id) == FTHD_PRODUCT_ID;
}

void
facetimehd_attach(struct device *parent, struct device *self, void *aux)
{
	struct facetimehd_softc *sc = (struct facetimehd_softc *)self;
	struct pci_attach_args *pa = aux;
	static const bus_size_t offsets[] = {
		0x0000, 0x0004, 0x000c, 0x0014,
		0x00a8, 0xd000, 0xd120, 0xd124
	};
	bus_addr_t base;
	pcireg_t raw, type, command;
	uint32_t value;
	size_t i;
	int mode, error;

	mode = self->dv_cfdata->cf_flags;
	if (mode > 103) {
		printf(": unsupported configuration flags %#x\n", mode);
		return;
	}
	/* Terminate the standard autoconf attachment line. */
	printf("\n");
	if (mode != 0 && mode != 1 && mode != 2 && mode != 3 && mode != 4 && mode != 5 && mode != 6 && mode != 7 && mode != 8 && mode != 9 && mode != 10 && mode != 11 && mode != 12 && mode != 13 && mode != 14 && mode != 15 && mode != 16 && mode != 17 && mode != 18 && mode != 19 && mode != 20 && mode != 21 && mode != 22 && mode != 23 && mode != 24 && mode != 25 && mode != 26 && mode != 27 && mode != 28 && mode != 29 && mode != 30 && mode != 31 && mode != 32 && mode != 33 && mode != 34 && mode != 35 && mode != 36 && mode != 37 && mode != 38 && mode != 39 && mode != 40 && mode != 41 && mode != 42 && mode != 43 && mode != 44 && mode != 45 && mode != 46 && mode != 47 && mode != 48 && mode != 49 && mode != 50 && mode != 51 && mode != 52 && mode != 53 && mode != 54 && mode != 55 && mode != 56 && mode != 57 && mode != 58 && mode != 59 && mode != 60 && mode != 61 && mode != 62 && mode != 63 && mode != 64 && mode != 65 && mode != 66 && mode != 67 && mode != 68 && mode != 69 && mode != 70 && mode != 71 && mode != 72 && mode != 73 && mode != 74 && mode != 75 && mode != 76 && mode != 77 && mode != 78 && mode != 79 && mode != 80 && mode != 81 && mode != 82 && mode != 83 && mode != 84 && mode != 85 && mode != 86 && mode != 87 && mode != 88 && mode != 89 && mode != 90 && mode != 91 && mode != 92 && mode != 93 && mode != 94 && mode != 95 && mode != 96 && mode != 97 && mode != 98 && mode != 99 && mode != 100 && mode != 101 && mode != 102 && mode != 103) {
		printf("%s: unsupported configuration flags %#x\n", self->dv_xname, mode);
		return;
	}

	sc->sc_ih134=NULL;sc->sc_attempt134=0;
	sc->sc_mapped = 0;
	sc->sc_fw_mapped = 0;
	sc->sc_fw_pending = 0;
	sc->sc_live111 = NULL;
	memset(sc->sc_time113,0,sizeof(sc->sc_time113));
	sc->sc_time113[0]=2;
	memset(sc->sc_trace114,0,sizeof(sc->sc_trace114));
	sc->sc_trace114[0]=4;
	sc->sc_video119_child=NULL;sc->sc_video119_open=0;
 memset(sc->sc_pool145,0,sizeof(sc->sc_pool145));sc->sc_pool145_count=0;sc->sc_pool145_busy=0;
 memset(sc->sc_retired_serial,0,sizeof(sc->sc_retired_serial));
 sc->sc_pool146_retired_count=0;sc->sc_pool146_exposed=0;
 memset(sc->sc_queue147,0,sizeof(sc->sc_queue147));
 sc->sc_queue147_head=sc->sc_queue147_count=sc->sc_queue147_mask=0;
 memset(sc->sc_done149,0,sizeof(sc->sc_done149));memset(sc->sc_done149_seq,0,sizeof(sc->sc_done149_seq));
 memset(sc->sc_done162_us,0,sizeof(sc->sc_done162_us));
 sc->sc_done149_head=sc->sc_done149_count=sc->sc_done149_mask=sc->sc_diag149_sequence=0;
 sc->sc_last162_us=0;
 sc->sc_mmap151_mode=sc->sc_mmap151_error=0;
 sc->sc_mmap154_eof=sc->sc_mmap154_error=0;
#ifdef FTHD_VM158
 sc->sc_refault158_hits=sc->sc_refault158_closed=sc->sc_refault158_slot=sc->sc_refault158_page=0;
#endif
#ifdef FTHD_VM157
 sc->sc_vm157_reclaims=sc->sc_vm157_freed=sc->sc_vm157_busy=0;sc->sc_vm157_bytes=0;
#endif
 sc->sc_stream152_started=sc->sc_stream152_stopping=0;
 sc->sc_dq153_generation=sc->sc_dq153_busy=sc->sc_dq153_waits=sc->sc_dq153_signals=0;
 sc->sc_dq153_cancels=sc->sc_dq153_completed=sc->sc_dq153_eagain=0;
 sc->sc_mmap151_source=sc->sc_mmap151_published=sc->sc_mmap151_skipped=sc->sc_mmap151_zeroed=0;
	sc->sc_stream122=0;sc->sc_pending122_ns[0]=sc->sc_pending122_ns[1]=0;
	sc->sc_boundary123_probe=sc->sc_boundary123_reported=sc->sc_boundary123_error=0;
	sc->sc_waits133a=sc->sc_immediate133a=sc->sc_fast133a=sc->sc_slow133a=sc->sc_polls133a=0;
 memset(&sc->sc_ack138,0,sizeof(sc->sc_ack138));
 memset(&sc->sc_ack139,0,sizeof(sc->sc_ack139));
 sc->sc_windows133b=sc->sc_hits133b=sc->sc_polls133b=sc->sc_sleeps133b=0;
 sc->sc_worker133=sc->sc_pause133_site=sc->sc_wakes133=0;memset(sc->sc_pauses133,0,sizeof(sc->sc_pauses133));
 sc->sc_pending131=0;sc->sc_h2tstart129=0;sc->sc_session124=0;sc->sc_cookie_base204=0;sc->sc_restart124_attempted=sc->sc_cancel124=sc->sc_hide124_tail=0;
	sc->sc_reused127=0;
 sc->sc_cmd128_base=0;memset(sc->sc_cmd128_op,0,sizeof(sc->sc_cmd128_op));
 memset(sc->sc_cmd128_state,0,sizeof(sc->sc_cmd128_state));
 sc->sc_cmd128_active=sc->sc_cmd128_published=sc->sc_cmd128_completed=sc->sc_cmd128_reuses=0;
	memset(sc->sc_desc124,0,sizeof(sc->sc_desc124));
	memset(sc->sc_export124_saved,0,sizeof(sc->sc_export124_saved));
	sc->sc_video120_active=0;sc->sc_video120_busy=0;sc->sc_video120_delivered=0;
 sc->sc_read_mmap_parent = sc->sc_read_epochs = sc->sc_read_prefix = 0;
	sc->sc_single116=0;
	sc->sc_stop118_requested=sc->sc_stop118_observed=0;
	sc->sc_stop118_cutoff=sc->sc_stop118_returns=sc->sc_stop118_drained=0;
	memset(sc->sc_cookie116,0,sizeof(sc->sc_cookie116));
	memset(sc->sc_slot116,0,sizeof(sc->sc_slot116));
	memset(sc->sc_submit116,0,sizeof(sc->sc_submit116));
	memset(sc->sc_done116,0,sizeof(sc->sc_done116));
	memset(sc->sc_ready116,0,sizeof(sc->sc_ready116));
	for (unsigned int i=0;i<8;i++) sc->sc_queue112[i]=NULL;
	sc->sc_queue112_ready=sc->sc_queue112_head=sc->sc_queue112_count=0;
	sc->sc_queue112_produced=sc->sc_queue112_acked=sc->sc_queue112_dropped=0;
	sc->sc_run110_registered = 0;
	sc->sc_run110_state = 0;
	sc->sc_run110_error = 0;
	sc->sc_run110_initial = 0;
	sc->sc_isp_mapped = 0;
	sc->sc_isp_started = 0;
	sc->sc_dmat = pa->pa_dmat;
	sc->sc_pc = pa->pa_pc;
	sc->sc_tag = pa->pa_tag;

	command = pci_conf_read(pa->pa_pc, pa->pa_tag,
	    PCI_COMMAND_STATUS_REG);

	if (mode >= 97 && fthd_aspm98(sc) != 0)
		return;

	fthd_link99(sc, "after-early-disable");

	/* Inspect only the low DWORD of each known BAR; no BAR1/2 mapping. */
	for (i = 0; i < 3; i++) {
		raw = pci_conf_read(pa->pa_pc, pa->pa_tag,
		    FTHD_BAR0 + (int)i * 8);
	}

	/* This stage does not explicitly enable memory decoding or bus master. */
	if ((command & PCI_COMMAND_MEM_ENABLE) == 0) {
		printf("%s: PCI memory decoding disabled\n", self->dv_xname);
		return;
	}
	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, FTHD_BAR0);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) !=
	    type) {
		printf("%s: unexpected BAR0 type (%08x)\n", self->dv_xname, raw);
		return;
	}
	if (pci_mapreg_map(pa, FTHD_BAR0, type, 0,
	    &sc->sc_memt, &sc->sc_memh, &base, &sc->sc_memsz,
	    FTHD_BAR0_LIMIT) != 0) {
		printf("%s: BAR0 mapping failed\n", self->dv_xname);
		return;
	}
	sc->sc_mapped = 1;

	for (i = 0; i < nitems(offsets); i++) {
		if (sc->sc_memsz < sizeof(value) ||
		    offsets[i] > sc->sc_memsz - sizeof(value)) {
			printf("%s: BAR0 too small\n", self->dv_xname);
			bus_space_unmap(sc->sc_memt, sc->sc_memh, sc->sc_memsz);
			sc->sc_mapped = 0;
			return;
		}
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);
	}
	if (mode >= 86) {
		error = fthd_s2_clear87(sc);
		if (error != 0) {
			printf("%s: s2_clear87 failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 1) {
		error = fthd_s2_link(sc);
		if (error != 0) {
			printf("%s: s2_link failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode == 2) {
		error = fthd_s2_pll_reset(sc);
		if (error != 0) {
			printf("%s: s2_pll_reset failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 5) {
		error = fthd_ddr_preinit(sc);
		if (error != 0) {
			printf("%s: ddr_preinit failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 6) {
		error = fthd_ctrl9c_prepare(sc);
		if (error != 0) {
			printf("%s: ctrl9c_prepare failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 3) {
		error = fthd_s2_pll_observe(sc, mode >= 4);
		if (error != 0) {
			printf("%s: s2_pll_observe failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode == 7) {
		error = fthd_a8_experiment(sc);
		if (error != 0) {
			printf("%s: a8_experiment failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 8) {
		error = fthd_ddr_pll_initial(sc);
		if (error != 0) {
			printf("%s: ddr_pll_initial failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 9) {
		error = fthd_ddr_straps(sc);
		if (error != 0) {
			printf("%s: ddr_straps failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 10) {
		error = fthd_vdl_calibrate(sc);
		if (error != 0) {
			printf("%s: vdl_calibrate failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 11) {
		error = fthd_vdl_override(sc);
		if (error != 0) {
			printf("%s: vdl_override failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 12) {
		error = fthd_vtt_setup(sc);
		if (error != 0) {
			printf("%s: vtt_setup failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 13) {
		error = fthd_phy_prepare(sc);
		if (error != 0) {
			printf("%s: phy_prepare failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 14) {
		error = fthd_ddr_first_command(sc);
		if (error != 0) {
			printf("%s: ddr_first_command failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 15) {
		error = fthd_ddr_config(sc);
		if (error != 0) {
			printf("%s: ddr_config failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 16) {
		error = fthd_ddr_modes(sc);
		if (error != 0) {
			printf("%s: ddr_modes failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 17) {
		error = fthd_ddr_final(sc);
		if (error != 0) {
			printf("%s: ddr_final failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 18) {
		error = fthd_ddr_test(sc, pa);
		if (error != 0) {
			printf("%s: ddr_test failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 19) {
		error = fthd_ddr_extended(sc, pa);
		if (error != 0) {
			printf("%s: ddr_extended failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 20) {
		error = fthd_ddr_sparse(sc, pa);
		if (error != 0) {
			printf("%s: ddr_sparse failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 21) {
		error = fthd_isp_prepare(sc, pa);
		if (error != 0) {
			printf("%s: isp_prepare failed: error %d\n", self->dv_xname, error);
			return;
		}
	}
	if (mode >= 22) {
		error = fthd_fw_schedule(sc, pa);
		if (error)
			printf("%s: firmware setup failed: error %d\n", self->dv_xname, error);
		fthd_link99(sc, "attach-exit");

		return;
	}
}

int
facetimehd_detach(struct device *self, int flags)
{
	struct facetimehd_softc *sc = (struct facetimehd_softc *)self;

	if (sc->sc_run110_registered || sc->sc_fw_pending || sc->sc_isp_started || sc->sc_dma86 != NULL)
		return EBUSY;
	if (sc->sc_ih134) {
		pci_intr_disestablish(sc->sc_pc,sc->sc_ih134);sc->sc_ih134=NULL;
	}
	if (sc->sc_isp_mapped && !sc->sc_isp_started) {
		bus_space_unmap(sc->sc_ispt, sc->sc_isph, sc->sc_ispsz);
		sc->sc_isp_mapped = 0;
	}
	if (sc->sc_fw_mapped && !sc->sc_isp_started) {
		bus_space_unmap(sc->sc_fwt, sc->sc_fwh, sc->sc_fwsz);
		sc->sc_fw_mapped = 0;
	}
	if (sc->sc_mapped) {
		bus_space_unmap(sc->sc_memt, sc->sc_memh, sc->sc_memsz);
		sc->sc_mapped = 0;
	}
	return 0;
}

/* No readback on the indexed D128/D12C pair: retain Linux write order. */
static void
fthd_s2_write(struct facetimehd_softc *sc, bus_size_t off, uint32_t value)
{
	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, off, value);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, off, sizeof(value),
	    BUS_SPACE_BARRIER_WRITE);
}

static int
fthd_s2_link(struct facetimehd_softc *sc)
{
	uint32_t before, d000, d124;

	if (!sc->sc_mapped || sc->sc_memsz < 0xd130) {
		return ENXIO;
	}

	before = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0xd000);
	if (before == 0xffffffff) {
		return EIO;
	}
	fthd_s2_write(sc, 0xd000, before | 0x10);
	fthd_s2_write(sc, 0xd120, 0x1804);
	fthd_s2_write(sc, 0xd124, 0x00ac5800);
	fthd_s2_write(sc, 0xd120, 0x1804);

	/* Linux checks this readback before touching D128/D12C. */
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0xd000, 0x130,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	d124 = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0xd124);

	if (d124 != 0x00ac5800)
		return EIO;

	fthd_s2_write(sc, 0xd128, 0x1f08);
	fthd_s2_write(sc, 0xd12c, 0x80008610);
	fthd_s2_write(sc, 0xd128, 0x1608);
	fthd_s2_write(sc, 0xd12c, 0x8000fc00);
	fthd_s2_write(sc, 0xd128, 0x1f08);
	fthd_s2_write(sc, 0xd12c, 0x80008610);
	fthd_s2_write(sc, 0xd128, 0x1708);
	fthd_s2_write(sc, 0xd12c, 0x800005bf);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0xd000, 0x130,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	/* Read known registers after the sequence; do not read indexed D12C. */
	d000 = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0xd000);
	(void)bus_space_read_4(sc->sc_memt, sc->sc_memh, 0xd120);
	d124 = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0xd124);

	if (d000 == 0xffffffff || (d000 & 0x10) == 0) {
		return EIO;
	}

	return 0;
}

static void
fthd_pll_snapshot(struct facetimehd_softc *sc, const char *phase)
{
	static const bus_size_t offsets[] = {
		0x0004, 0x000c, 0x0014, 0x002c, 0x00a8, 0x0100
	};

	size_t i;

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0, 0x104,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	for (i = 0; i < nitems(offsets); i++) {
		(void)bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);
	}
}

static void
fthd_pll_write(struct facetimehd_softc *sc, bus_size_t off, uint32_t value)
{
	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, off, value);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, off, sizeof(value),
	    BUS_SPACE_BARRIER_WRITE);
}

static int
fthd_s2_pll_reset(struct facetimehd_softc *sc)
{
	uint32_t value;

	if (!sc->sc_mapped || sc->sc_memsz < 0x104)
		return ENXIO;

	fthd_pll_snapshot(sc, "BEFORE");
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x0014);
	if (value == 0xffffffff) {
		return EIO;
	}

	/* Same five writes and 10 ms delay as Linux fthd_hw_s2_pll_reset(). */
	fthd_pll_write(sc, 0x002c, 0x00000040);
	fthd_pll_write(sc, 0x002c, 0x00000000);
	fthd_pll_write(sc, 0x0100, 0xbcbc1500);
	fthd_pll_write(sc, 0x0014, 0x00000000);

	/* Flush preceding posted writes before starting the requested delay. */
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x0014, sizeof(value),
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x0014);

	delay(10000);

	fthd_pll_write(sc, 0x0014, 0x00000003);
	fthd_pll_snapshot(sc, "AFTER");

	return 0;
}

/* Raw observation only: the supplied Linux lock loop contradicts its header. */
static int
fthd_s2_pll_observe(struct facetimehd_softc *sc, int readback)
{
	uint32_t ref, value, previous, first, last, seen_set, seen_clear;
	unsigned int i, changes, printed;
	int error;
 int native73=sc->sc_run110_registered && sc->sc_worker133 &&
     sc->sc_video120_active && sc->sc_session124==1 && !sc->sc_dma86 &&
     sc->sc_native54_status[2] && sc->sc_native54_status[3] &&
     !sc->sc_native54_status[5] && sc->sc_native54_status[6]==6;
 unsigned int checkpoints73=0;
 uint64_t timing73=0,receipt73;

	if (!sc->sc_mapped || sc->sc_memsz < 0x514)
		return ENXIO;
	ref = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x0004);

	/* Only the reference-clock branch observed on this MacBook is tested. */
	if (ref == 0xffffffff || (ref & 0x8) == 0) {
		return EIO;
	}
	first = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x000c);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x0014);
	if (first == 0xffffffff || value == 0xffffffff)
		return EIO;

	if (readback && (error = fthd_pll_params_read(sc, "BEFORE", 0)) != 0)
		return error;
	/* Parameters precede the single reset, as in fthd_hw_s2_pll_init(). */

	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x0510, 0x0048007d);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x0510, 4, BUS_SPACE_BARRIER_WRITE);

	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x0024, 0x19280904);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x0024, 4, BUS_SPACE_BARRIER_WRITE);

	if (readback && (error = fthd_pll_params_read(sc, "PROGRAMMED", 1)) != 0)
		return error;
	error = fthd_s2_pll_reset(sc);
	if (error != 0)
		return error;

	if (readback && (error = fthd_pll_params_read(sc, "AFTER_RESET", 1)) != 0)
		return error;

	previous = first;
	last = first;
	seen_set = seen_clear = 0;
	changes = printed = 0;

 if(native73)timing73=fthd_lat64_begin(sc,205,64,10001);
	for (i = 0; i <= 10000; i++) {
  if(native73 && i && !(i%64)) {
   checkpoints73++;
   error=fthd_cold72_pause(sc,3,6);
   if(error)goto samples73_out;
  }
		if (i != 0)
			delay(10);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x000c, 4,
		    BUS_SPACE_BARRIER_READ);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x000c);
		if (value == 0xffffffff) {
			error=EIO;goto samples73_out;
		}
		seen_set |= value;
		seen_clear |= ~value;
		if (value != previous)
			changes++;
		if (i == 0 || i == 10000 ||
		    (value != previous && printed < 32)) {
			printed++;
		}
		previous = last = value;
	}

 error=0;
samples73_out:
 if(native73) {
  if(timing73)fthd_lat64_end(timing73,error);
  receipt73=fthd_lat64_begin(sc,206,checkpoints73,i);
  fthd_lat64_end(receipt73,error);
 }
 return error;
}

/* Comparison is diagnostic: readable masks/side effects are not established. */
static int
fthd_pll_params_read(struct facetimehd_softc *sc, const char *phase, int compare)
{
	static const bus_size_t offsets[] = { 0x0510, 0x0024 };

	uint32_t value;
	size_t i;

	if (!sc->sc_mapped || sc->sc_memsz < 0x514)
		return ENXIO;
	for (i = 0; i < nitems(offsets); i++) {
		bus_space_barrier(sc->sc_memt, sc->sc_memh, offsets[i], 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);

		if (value == 0xffffffff) {
			return EIO;
		}
	}
	return 0;
}

/* Supplied Linux fthd_hw_s2_preinit_ddr_controller_soc(): same write order. */
static int
fthd_ddr_preinit(struct facetimehd_softc *sc)
{
	bus_size_t off;

	if (!sc->sc_mapped || sc->sc_memsz < 0x1120)
		return ENXIO;

	for (off = 0x1100; off <= 0x111c; off += 4) {
		fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, off, 0x203);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, off, 4,
		    BUS_SPACE_BARRIER_WRITE);
	}

	return 0;
}

/* Both writes use the original read, as in Linux DDR-controller setup. */
static int
fthd_ctrl9c_prepare(struct facetimehd_softc *sc)
{
	uint32_t original, clear_value, set_value, after;

	if (!sc->sc_mapped || sc->sc_memsz < 0xa0)
		return ENXIO;

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x009c, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	original = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x009c);

	if (original == 0xffffffff) {
		return EIO;
	}
	clear_value = original & 0xfffffcff;
	set_value = original | 0x00000300;

	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x009c, clear_value);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x009c, 4, BUS_SPACE_BARRIER_WRITE);

	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x009c, set_value);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x009c, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);

	after = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x009c);

	if (after == 0xffffffff) {
		return EIO;
	}

	return 0;
}

/* Diagnostic continuation with unresolved lock, not a successful lock gate. */
static int
fthd_a8_experiment(struct facetimehd_softc *sc)
{
	uint32_t before, written, after, cmu_before, value, previous;
	uint32_t seen_set = 0, seen_clear = 0;
	unsigned int i, changes = 0, printed = 0;

	if (!sc->sc_mapped || sc->sc_memsz < 0xac)
		return ENXIO;

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0, 0xac,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	before = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x00a8);
	cmu_before = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x000c);

	if (before == 0xffffffff || cmu_before == 0xffffffff)
		return EIO;
	written = before | 1;

	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x00a8, written);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x00a8, 4,
	    BUS_SPACE_BARRIER_WRITE);

	delay(10000);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x00a8, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	after = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x00a8);

	if (after == 0xffffffff)
		return EIO;
	previous = cmu_before;

	for (i = 0; i <= 10000; i++) {
		if (i != 0)
			delay(10);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x000c, 4, BUS_SPACE_BARRIER_READ);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x000c);
		if (value == 0xffffffff) {
			return EIO;
		}
		seen_set |= value;
		seen_clear |= ~value;
		if (value != previous)
			changes++;
		if (i == 0 || i == 10000 || (value != previous && printed < 32)) {
			printed++;
		}
		previous = value;
	}

	return 0;
}

/* The last allowed sample can succeed. All-ones is never accepted as lock. */
static int
fthd_wait_set(struct facetimehd_softc *sc, const char *label,
    bus_size_t off, uint32_t mask)
{
	uint32_t value = 0;
	unsigned int i;

	if (!sc->sc_mapped || off + 4 > sc->sc_memsz)
		return ENXIO;

	for (i = 0; i <= 10000; i++) {
		if (i != 0)
			delay(10);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, off, 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, off);

		if (value == 0xffffffff) {
			return EIO;
		}
		if ((value & mask) == mask) {
			return 0;
		}
	}

	return ETIMEDOUT;
}

static void
fthd_ddr_write(struct facetimehd_softc *sc, bus_size_t off, uint32_t value)
{
	fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, off, value);
	bus_space_barrier(sc->sc_memt, sc->sc_memh, off, 4, BUS_SPACE_BARRIER_WRITE);
}

/* Read previously exercised A8/9C to drain writes before timed/reset boundaries. */
static int
fthd_ddr_readback(struct facetimehd_softc *sc, bus_size_t off, uint32_t written)
{
	uint32_t value;

	bus_space_barrier(sc->sc_memt, sc->sc_memh, off, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, off);

	if (value == 0xffffffff)
		return EIO;
	return 0;
}

static int
fthd_ddr_pll_initial(struct facetimehd_softc *sc)
{
	uint32_t a8;
	int error;

	if (!sc->sc_mapped || sc->sc_memsz < 0x2bac)
		return ENXIO;
	error = fthd_wait_set(sc, "S2LOCK", 0x000c, 0x00008000);
	if (error != 0)
		return error;

	a8 = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x00a8);
	if (a8 == 0xffffffff)
		return EIO;
	fthd_ddr_write(sc, 0x00a8, a8 | 1);
	if ((error = fthd_ddr_readback(sc, 0x00a8, a8 | 1)) != 0)
		return error;

	delay(10000);

	fthd_ddr_write(sc, 0x00a8, 0x00000281);
	fthd_ddr_write(sc, 0x009c, 0x000fffff);
	if ((error = fthd_ddr_readback(sc, 0x009c, 0x000fffff)) != 0)
		return error;

	delay(10000);

	fthd_ddr_write(sc, 0x009c, 0x000ffbff);
	if ((error = fthd_ddr_readback(sc, 0x009c, 0x000ffbff)) != 0)
		return error;

	fthd_ddr_write(sc, 0x2ba4, 0x2);
	fthd_ddr_write(sc, 0x2ba8, 0x2);
	fthd_ddr_write(sc, 0x20f8, 0x3f4);
	fthd_ddr_write(sc, 0x2434, 0x40);
	fthd_ddr_write(sc, 0x2438, 0x10000000);
	fthd_ddr_write(sc, 0x2424, 0x4);
	fthd_ddr_write(sc, 0x2430, 0x01f37291);
	if ((error = fthd_wait_set(sc, "DDRPLL1", 0x2444, 0x2000)) != 0)
		return error;
	fthd_ddr_write(sc, 0x2430, 0x01f37205);
	if ((error = fthd_wait_set(sc, "DDRPLL2", 0x241c, 0x400)) != 0)
		return error;

	delay(10000);

	fthd_ddr_write(sc, 0x281c, 0x0c10);
	fthd_ddr_write(sc, 0x2814, 0x0010);
	if ((error = fthd_wait_set(sc, "DDRPLL3", 0x2810, 1)) != 0)
		return error;

	return 0;
}

/* Bounds match the two supplied Linux loops: 10000x10us and 100x1us. */
static int
fthd_strap_wait(struct facetimehd_softc *sc, const char *label,
    bus_size_t off, unsigned int attempts, unsigned int interval)
{
	uint32_t value = 0;
	unsigned int i;

	if (!sc->sc_mapped || off + 4 > sc->sc_memsz || attempts == 0)
		return ENXIO;

	for (i = 0; i < attempts; i++) {
		if (i != 0)
			delay(interval);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, off, 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, off);

		if (value == 0xffffffff) {
			return EIO;
		}
		if (value & 1) {
			return 0;
		}
	}

	return ETIMEDOUT;
}

static int
fthd_ddr_straps(struct facetimehd_softc *sc)
{
	uint32_t div, cfg, value;
	int error;

	if (!sc->sc_mapped || sc->sc_memsz < 0x28bc)
		return ENXIO;

	fthd_ddr_write(sc, 0x20a0, 0x10737545);
	fthd_ddr_write(sc, 0x20a4, 0x12643173);
	fthd_ddr_write(sc, 0x20a8, 0x0000ff3f);
	fthd_ddr_write(sc, 0x20b0, 0x046a00c2);
	fthd_ddr_write(sc, 0x2118, 0x0000101f);
	fthd_ddr_write(sc, 0x2820, 0x000001c0);
	fthd_ddr_write(sc, 0x28b0, 0x02159518);
	fthd_ddr_write(sc, 0x28b4, 0x00108307);
	fthd_ddr_write(sc, 0x28b0, 0x02159559);
	error = fthd_strap_wait(sc, "STRAPVALID", 0x28b8, 10000, 10);
	if (error != 0)
		return error;

	div = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x281c);

	if (div == 0xffffffff)
		return EIO;
	value = (div & 0xffffc700) | 0x810;
	fthd_ddr_write(sc, 0x281c, value);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2814, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	cfg = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2814);

	if (cfg == 0xffffffff)
		return EIO;
	fthd_ddr_write(sc, 0x2814, cfg & 0xfffffffd);
	error = fthd_strap_wait(sc, "PHYWORK", 0x2810, 100, 1);
	if (error != 0)
		return error;

	return 0;
}

/* Linux fthd_hw.c VDL sequence; stop before overrides and VTT. */
static int
fthd_vdl_wait(struct facetimehd_softc *sc, unsigned int pass,
    unsigned int attempts, uint32_t *result)
{
	uint32_t value = 0;
	unsigned int i;

	for (i = 0; i < attempts; i++) {
		if (i != 0)
			delay(1);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x284c, 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x284c);

		if (value == 0xffffffff) {
			return EIO;
		}
		if (value & 1) {
			*result = value;
			return 0;
		}
	}

	return ETIMEDOUT;
}

static int
fthd_vdl_calibrate(struct facetimehd_softc *sc)
{
	uint32_t value;
	int error;

	sc->sc_vdl_step = 0;
	if (!sc->sc_mapped || sc->sc_memsz < 0x2850)
		return ENXIO;

	fthd_ddr_write(sc, 0x2848, 0);
	fthd_ddr_write(sc, 0x2848, 0x103);
	error = fthd_vdl_wait(sc, 1, 100, &value);
	if (error != 0)
		return error;

	fthd_ddr_write(sc, 0x2848, 0);
	fthd_ddr_write(sc, 0x2848, 0);
	fthd_ddr_write(sc, 0x2848, 0x200);
	error = fthd_vdl_wait(sc, 2, 1000, &value);
	if (error != 0)
		return error;
	if ((value & 2) == 0) {
		return EIO;
	}
	sc->sc_vdl_step = (value & 0x0ffc) >> 2;

	return 0;
}

/* Supplied Linux fthd_hw.c: conditional channel fine/coarse overrides. */
static int
fthd_vdl_override(struct facetimehd_softc *sc)
{
	uint32_t chan, fine, coarse, scaled, value;

	if (!sc->sc_mapped || sc->sc_memsz < 0x2858)
		return ENXIO;

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2854, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	chan = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2854);

	if (chan == 0xffffffff)
		return EIO;
	if (chan & 2) {
		return 0;
	}
	/* Diagnostic gate: do not apply an override derived from a zero step. */
	if (sc->sc_vdl_step == 0 || sc->sc_vdl_step > 1023) {
		return EIO;
	}
	fine = ((chan >> 8) & 0x3f) | 0x10100;
	scaled = (sc->sc_vdl_step >> 4) * 3;
	coarse = 0x10000;
	if (scaled > 10)
		coarse |= ((scaled + 118) >> 1) & 0x3f;

	fthd_ddr_write(sc, 0x2834, fine);
	fthd_ddr_write(sc, 0x2830, coarse);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2830, 8,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2834);

	if (value == 0xffffffff)
		return EIO;

	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2830);

	if (value == 0xffffffff)
		return EIO;

	return 0;
}

/* Supplied Linux Virtual VTT sequence; stop before ZQ/PVT compensation. */
static int
fthd_vtt_setup(struct facetimehd_softc *sc)
{
	static const bus_size_t offsets[] = { 0x2864, 0x2868, 0x285c };
	static const uint32_t values[] = { 0x01cf7fff, 0x00077fff, 0x4 };
	uint32_t value;
	size_t i;

	if (!sc->sc_mapped || sc->sc_memsz < 0x286c)
		return ENXIO;

	for (i = 0; i < nitems(offsets); i++)
		fthd_ddr_write(sc, offsets[i], values[i]);
	/* Diagnostic readback after the entire Linux write sequence. */
	for (i = 0; i < nitems(offsets); i++) {
		bus_space_barrier(sc->sc_memt, sc->sc_memh, offsets[i], 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);

		if (value == 0xffffffff) {
			return EIO;
		}
	}

	return 0;
}

/* Supplied Linux ZQ/PVT and pad sequence, stopping before DDR_2004. */
static int
fthd_phy_prepare(struct facetimehd_softc *sc)
{
	uint32_t period, rd_delay, idle, written, value;

	if (!sc->sc_mapped || sc->sc_memsz < 0x2bb0)
		return ENXIO;
	/* Same configured nominal speed as the preceding PLL/strap sequence. */
	period = 1000000 / 450;
	rd_delay = 4;
	if (period >= 400) {
		if (period > 900)
			rd_delay = 1;
		rd_delay += 5;
	}

	fthd_ddr_write(sc, 0x283c, 0xc0fff);
	fthd_ddr_write(sc, 0x2840, 2);
	fthd_ddr_write(sc, 0x2ba4, 2);
	fthd_ddr_write(sc, 0x2b60, rd_delay);
	fthd_ddr_write(sc, 0x2b64, 2);
	fthd_ddr_write(sc, 0x2bac, 3);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2ba0, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	idle = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2ba0);

	if (idle == 0xffffffff) {
		return EIO;
	}
	written = idle & 0xff0fffff;
	fthd_ddr_write(sc, 0x2ba0, written);
	/* Read same register before delay; comparison remains diagnostic. */

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2ba0, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2ba0);

	if (value == 0xffffffff)
		return EIO;

	delay(500);

	return 0;
}

/* Linux DDR_2004/2014 sequence and fthd_hw_ddr_status_busy criterion. */
static int
fthd_ddr_first_command(struct facetimehd_softc *sc)
{
	uint32_t value = 0;
	unsigned int i;

	if (!sc->sc_mapped || sc->sc_memsz < 0x201c)
		return ENXIO;

	fthd_ddr_write(sc, 0x2004, 0);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2004, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2004);

	if (value == 0xffffffff)
		return EIO;

	delay(10000);

	fthd_ddr_write(sc, 0x2014, 0xab0a);

	for (i = 0; i < 10000; i++) {
		if (i != 0)
			delay(10);
		bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2018, 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2018);

		if (value == 0xffffffff) {
			return EIO;
		}
		if ((value & 1) == 0)
			break;
	}
	if (i == 10000) {
		return ETIMEDOUT;
	}

	delay(10000);

	return 0;
}

/* Linux model=4 branch; stop before fthd_hw_ddr_rewrite_mode_regs(). */
static int
fthd_ddr_config(struct facetimehd_softc *sc)
{
	static const bus_size_t offsets[] = { 0x3204, 0x3208, 0x3200 };

	uint32_t value;
	size_t i;

	if (!sc->sc_mapped || sc->sc_memsz < 0x320c)
		return ENXIO;

	fthd_ddr_write(sc, 0x3204, 0);

	bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x28b8, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x28b8);

	if (value == 0xffffffff) {
		return EIO;
	}
	fthd_ddr_write(sc, 0x3208, 0x1fffffff);
	fthd_ddr_write(sc, 0x3200, 0x1040);
	for (i = 0; i < nitems(offsets); i++) {
		bus_space_barrier(sc->sc_memt, sc->sc_memh, offsets[i], 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);

		if (value == 0xffffffff) {
			return EIO;
		}
	}

	return 0;
}

/* Supplied fthd_hw_ddr_rewrite_mode_regs(), configured 450MHz branch. */
static int
fthd_ddr_modes(struct facetimehd_softc *sc)
{
	static const uint32_t commands[] = { 0x02000802, 3, 1, 0x17003000 };
	uint32_t value = 0;
	unsigned int cmd, i;

	if (!sc->sc_mapped || sc->sc_memsz < 0x201c)
		return ENXIO;

	for (cmd = 0; cmd < nitems(commands); cmd++) {
		fthd_ddr_write(sc, 0x2014, commands[cmd]);

		for (i = 0; i < 500; i++) {
			if (i != 0)
				delay(5);
			bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x2018, 4,
			    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
			value = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x2018);

			if (value == 0xffffffff) {
				return EIO;
			}
			if ((value & 1) == 0)
				break;
		}
		if (i == 500) {
			return ETIMEDOUT;
		}
	}

	return 0;
}

/* Last two writes of supplied fthd_hw_s2_init_ddr_controller_soc(). */
static int
fthd_ddr_final(struct facetimehd_softc *sc)
{
	static const bus_size_t offsets[] = { 0x2014, 0x2008, 0x2018 };
	uint32_t value;
	size_t i;

	if (!sc->sc_mapped || sc->sc_memsz < 0x201c)
		return ENXIO;

	fthd_ddr_write(sc, 0x2014, 0x20000);
	fthd_ddr_write(sc, 0x2008, 1);
	for (i = 0; i < nitems(offsets); i++) {
		bus_space_barrier(sc->sc_memt, sc->sc_memh, offsets[i], 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);

		if (value == 0xffffffff) {
			return EIO;
		}
	}

	return 0;
}

/* Linux resource index 2 = PCI BAR at 0x18; called BAR1 in our logs.
 * Diagnostic pattern differs from Linux prandom: two complementary passes.
 * Destructive to offsets 0..511, before any firmware/ISP activity.
 * Mapping is released on every return after successful mapping.
 */
static int
fthd_ddr_test(struct facetimehd_softc *sc, struct pci_attach_args *pa)
{
	bus_space_tag_t tag;
	bus_space_handle_t handle;
	bus_addr_t base;
	bus_size_t size;
	pcireg_t raw, type;
	uint32_t expected, value;
	unsigned int pass, i;
	int error = 0;

	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, 0x18);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) != type) {
		return EIO;
	}

	if (pci_mapreg_map(pa, 0x18, type, 0, &tag, &handle, &base, &size, 0x1000) != 0) {
		printf("%s: could not map BAR1\n", sc->sc_dev.dv_xname);
		return EIO;
	}

	if (size < 512) {
		error = EIO;
		goto out;
	}
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < 128; i++) {
			expected = 0x13579bdfU ^ (0x01010101U * i);
			if (pass != 0)
				expected = ~expected;
			bus_space_write_4(tag, handle, i * 4, expected);
		}
		bus_space_barrier(tag, handle, 0, 512,
		    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);

		for (i = 0; i < 128; i++) {
			expected = 0x13579bdfU ^ (0x01010101U * i);
			if (pass != 0)
				expected = ~expected;
			value = bus_space_read_4(tag, handle, i * 4);
			if (value != expected) {
				error = EIO;
				goto out;
			}
		}
	}
out:
	bus_space_unmap(tag, handle, size);

	return error;
}

/* Additional destructive diagnostic, not a Linux calibration algorithm.
 * Unique word patterns within 64KiB: odd multiplication is bijective mod2^32.
 * Immediate readback precedes requested delay; delayed read runs in reverse.
 * No writes occur between immediate and delayed verification.
 */
static int
fthd_ddr_extended(struct facetimehd_softc *sc, struct pci_attach_args *pa)
{
	bus_space_tag_t tag;
	bus_space_handle_t handle;
	bus_addr_t base;
	bus_size_t size;
	pcireg_t raw, type;
	uint32_t expected, value;
	unsigned int pass, phase, i, index;
	int error = 0;

	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, 0x18);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) != type) {
		return EIO;
	}

	if (pci_mapreg_map(pa, 0x18, type, 0, &tag, &handle, &base, &size, 0x10000) != 0) {
		printf("%s: could not map BAR1\n", sc->sc_dev.dv_xname);
		return EIO;
	}

	if (size < 65536) {
		error = EIO;
		goto out;
	}
	for (pass = 0; pass < 2; pass++) {
		for (i = 0; i < 16384; i++) {
			expected = 0x13579bdfU ^ (0x9e3779b1U * i);
			if (pass != 0)
				expected = ~expected;
			bus_space_write_4(tag, handle, i * 4, expected);
		}
		bus_space_barrier(tag, handle, 0, 65536,
		    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
		for (phase = 0; phase < 2; phase++) {
			if (phase != 0) {
				delay(10000);

				bus_space_barrier(tag, handle, 0, 65536, BUS_SPACE_BARRIER_READ);
			}

			for (i = 0; i < 16384; i++) {
				index = phase == 0 ? i : 16383 - i;
				expected = 0x13579bdfU ^ (0x9e3779b1U * index);
				if (pass != 0)
					expected = ~expected;
				value = bus_space_read_4(tag, handle, index * 4);
				if (value != expected) {
					error = EIO;
					goto out;
				}
			}
		}
	}
out:
	bus_space_unmap(tag, handle, size);

	return error;
}

/* Sparse destructive diagnostic in Linux's 8MiB firmware reservation.
 * All ten windows are written before any window is verified. Gaps untested.
 * Patterns use aperture-relative word address, not per-window index.
 */
static int
fthd_ddr_sparse(struct facetimehd_softc *sc, struct pci_attach_args *pa)
{
	bus_space_tag_t tag;
	bus_space_handle_t handle;
	bus_addr_t base;
	bus_size_t size;
	pcireg_t raw, type;
	uint32_t expected, value;
	static const bus_size_t windows[] = {
		0, 0x10000, 0x20000, 0x40000, 0x80000,
		0x100000, 0x180000, 0x200000, 0x400000, 0x7ff000
	};
	bus_size_t off;
	unsigned int pass, phase, w, i, index, word;
	int error = 0;

	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, 0x18);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) != type) {
		return EIO;
	}

	if (pci_mapreg_map(pa, 0x18, type, 0, &tag, &handle, &base, &size, 0x800000) != 0) {
		printf("%s: could not map BAR1\n", sc->sc_dev.dv_xname);
		return EIO;
	}

	if (size < 0x800000) {
		error = EIO;
		goto out;
	}
	for (pass = 0; pass < 2; pass++) {
		for (w = 0; w < nitems(windows); w++) {
			for (i = 0; i < 1024; i++) {
				off = windows[w] + i * 4;
				expected = 0x13579bdfU ^ (0x9e3779b1U * (uint32_t)(off / 4));
				if (pass != 0)
					expected = ~expected;
				bus_space_write_4(tag, handle, off, expected);
			}
			bus_space_barrier(tag, handle, windows[w], 4096,
			    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
		}
		for (phase = 0; phase < 2; phase++) {
			if (phase != 0) {
				delay(10000);
			}

			for (w = 0; w < nitems(windows); w++) {
				index = phase == 0 ? w : nitems(windows) - 1 - w;
				bus_space_barrier(tag, handle, windows[index], 4096, BUS_SPACE_BARRIER_READ);
				for (i = 0; i < 1024; i++) {
					word = phase == 0 ? i : 1023 - i;
					off = windows[index] + word * 4;
					expected = 0x13579bdfU ^ (0x9e3779b1U * (uint32_t)(off / 4));
					if (pass != 0)
						expected = ~expected;
					value = bus_space_read_4(tag, handle, off);
					if (value != expected) {
						error = EIO;
						goto out;
					}
				}
			}
		}
	}
out:
	bus_space_unmap(tag, handle, size);

	return error;
}

/* Next three writes from Linux fthd_hw_init, before isp_init.
 * PHY snapshot is deliberately omitted: supplied code reads ISP and restores S2.
 * Map BAR2 first so a mapping failure cannot leave these new writes half-issued.
 * Readbacks are diagnostics, not documented readiness criteria. No rollback.
 */
static int
fthd_isp_prepare(struct facetimehd_softc *sc, struct pci_attach_args *pa)
{
	bus_space_tag_t tag;
	bus_space_handle_t handle;
	bus_addr_t base;
	bus_size_t size;
	pcireg_t raw, type;
	uint32_t value;
	static const bus_size_t offsets[] = { 0xd108, 0xd104 };

	unsigned int i;
	int error = 0;

	if (!sc->sc_mapped || sc->sc_memsz < 0xd10c)
		return ENXIO;
	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, 0x20);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) != type) {
		return EIO;
	}

	if (pci_mapreg_map(pa, 0x20, type, 0, &tag, &handle, &base, &size, 0x41000) != 0) {
		printf("%s: could not map BAR2\n", sc->sc_dev.dv_xname);
		return EIO;
	}

	if (size < 0x40008) {
		printf("%s: BAR2 mapping is too small\n", sc->sc_dev.dv_xname);
		error = EIO;
		goto out;
	}

	fthd_s2_write(sc, 0xd108, 8);
	fthd_s2_write(sc, 0xd104, 12);
	for (i = 0; i < nitems(offsets); i++) {
		bus_space_barrier(sc->sc_memt, sc->sc_memh, offsets[i], 4,
		    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
		value = bus_space_read_4(sc->sc_memt, sc->sc_memh, offsets[i]);

		if (value == 0xffffffff) {
			error = EIO;
			goto out;
		}
	}

	fthd_reg97_write(sc, 1, tag, handle, 0x40004, 0);
	bus_space_barrier(tag, handle, 0x40004, 4,
	    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);

	value = bus_space_read_4(tag, handle, 0x40004);

	if (value == 0xffffffff)
		error = EIO;
out:
	bus_space_unmap(tag, handle, size);

	return error;
}

/* Firmware transfer only. Keep a bounded DDR mapping until mountroot.
 * No pointer to attach args is retained. Later stages start ISP postroot.
 */
static int
fthd_fw_schedule(struct facetimehd_softc *sc, struct pci_attach_args *pa)
{
	bus_addr_t base;
	bus_size_t limit = sc->sc_dev.dv_cfdata->cf_flags == 103 ? FTHD125_LIMIT :
	    sc->sc_dev.dv_cfdata->cf_flags >= 79 ? 0x1400000 :
	    sc->sc_dev.dv_cfdata->cf_flags >= 29 ? 0x1000000 : 0x800000;
	pcireg_t raw, type;

	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, 0x18);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) != type)
		return EIO;

	if (pci_mapreg_map(pa, 0x18, type, 0, &sc->sc_fwt, &sc->sc_fwh,
	    &base, &sc->sc_fwsz, limit) != 0)
		return EIO;
	sc->sc_fw_mapped = 1;

	if (sc->sc_fwsz < limit) {
		bus_space_unmap(sc->sc_fwt, sc->sc_fwh, sc->sc_fwsz);
		sc->sc_fw_mapped = 0;
		return EIO;
	}
	if (sc->sc_dev.dv_cfdata->cf_flags >= 25) {
		int error = fthd_isp26_map(sc, pa);
		if (error != 0) {
			bus_space_unmap(sc->sc_fwt, sc->sc_fwh, sc->sc_fwsz);
			sc->sc_fw_mapped = 0;
			return error;
		}
	}
	/* Register the fenced legacy route only after mappings exist. */
	if (sc->sc_dev.dv_cfdata->cf_flags == 103 && fthd_route134(sc, pa))
		return EIO;
	sc->sc_fw_pending = 1;

	config_mountroot(&sc->sc_dev, fthd_fw_mountroot);
	return 0;
}

/* Pack bytes explicitly for amd64 little-endian MMIO; zero-pad final word. */
static uint32_t
fthd_fw_word(const u_char *data, size_t length, size_t off)
{
	uint32_t value = 0;
	unsigned int j;

	for (j = 0; j < 4 && off + j < length; j++)
		value |= (uint32_t)data[off + j] << (j * 8);
	return value;
}

/* EARLY68: unpublished firmware or a reserved, not-yet-prepared SHM block.
 * Only the first native worker owns hardware. No DMA/capture is attached to this engine yet.
 * Preserve full passes/barriers/publication order; yield only at a quantum
 * boundary, then validate retained identity and any pending SHM command.
 */
#define FTHD_EARLY68_ROWS 64U
static uint32_t fthd_bulk66_chunk=2048;
static struct facetimehd_softc *fthd_early68_owner;
static uint64_t fthd_early68_sequence;
static uint64_t fthd_early68_rows[FTHD_EARLY68_ROWS][12];

struct fthd_early68_guard {
 struct facetimehd_softc *sc,*front;
 struct proc *thread;
 bus_space_tag_t fwt,memt,ispt;
 bus_space_handle_t fwh,memh,isph;
 bus_size_t fwsz,memsz,ispsz;
 pci_chipset_tag_t pc;pcitag_t tag;
 struct fthd_live111 *live,*queues[8];
 struct fthd_channel39 channels[7];
 struct fthd_shm_record43 *record,saved_record;
 struct fthd_cmd55_record *cmd,saved_cmd;
 uint32_t entry,request,request_tag,quantum,phase,detail;
 unsigned int isp,irq,masked,valid,num;
 uint64_t sequence,work_begin;
 int active;
};

static int
fthd_early68_valid(struct fthd_early68_guard *g)
{
 struct facetimehd_softc *sc=g->sc;pcireg_t fence;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(!g->active || fthd_early68_owner!=sc || curproc!=g->thread ||
     !sc->sc_run110_registered || !sc->sc_worker133 || sc->sc_run110_state!=3 ||
     sc->sc_pending131 || sc->sc_session124!=1 || !sc->sc_video120_active ||
     !sc->sc_fw_pending || !sc->sc_native54_status[5] || sc->sc_native54_status[4] ||
     sc->sc_native54_status[3] || sc->sc_native54_status[6]!=18 ||
     !sc->sc_mapped || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     sc->sc_fwt!=g->fwt || sc->sc_fwh!=g->fwh || sc->sc_fwsz!=g->fwsz ||
     sc->sc_memt!=g->memt || sc->sc_memh!=g->memh || sc->sc_memsz!=g->memsz ||
     sc->sc_ispt!=g->ispt || sc->sc_isph!=g->isph || sc->sc_ispsz!=g->ispsz ||
     sc->sc_pc!=g->pc || sc->sc_tag!=g->tag || sc->sc_active56_front!=g->front ||
     (unsigned int)sc->sc_isp_started!=g->isp || (unsigned int)sc->sc_irq102_on!=g->irq ||
     (unsigned int)sc->sc_irq102_masked!=g->masked ||
     (unsigned int)sc->sc_channels_valid!=g->valid || sc->sc_num_channels!=g->num ||
     sc->sc_dma86 || sc->sc_dma86_ready || sc->sc_s2_map87_done || sc->sc_dma87_synced ||
     sc->sc_capture88_attempted || sc->sc_start88_published || sc->sc_start88_completed ||
     sc->sc_requeue108_active || sc->sc_stop107_attempted ||
     sc->sc_probe135_armed || sc->sc_irq136_active ||
     !sc->sc_queue112_ready || sc->sc_live111!=g->live ||
     fthd_bulk66_chunk!=g->quantum)return EIO;
 for(i=0;i<8;i++)if(sc->sc_queue112[i]!=g->queues[i])return EIO;
 if(memcmp(sc->sc_channels,g->channels,sizeof(g->channels)))return EIO;
 if(!fthd_irq102_fenced(sc,&fence) || (fence&6)!=6)return EIO;
 if(g->record) {
  if(memcmp(g->record,&g->saved_record,sizeof(g->saved_record)) ||
      memcmp(g->cmd,&g->saved_cmd,sizeof(g->saved_cmd)))return EIO;
  /* Check original request and pending IO only after retained handles/fence. */
  bus_space_barrier(g->fwt,g->fwh,g->entry,12,BUS_SPACE_BARRIER_READ);
  if(bus_space_read_4(g->fwt,g->fwh,g->entry)!=0 ||
      bus_space_read_4(g->fwt,g->fwh,g->entry+4)!=g->request ||
      bus_space_read_4(g->fwt,g->fwh,g->entry+8)!=g->request_tag)return EIO;
  bus_space_barrier(g->fwt,g->fwh,g->cmd->entry,4,BUS_SPACE_BARRIER_READ);
  if(bus_space_read_4(g->fwt,g->fwh,g->cmd->entry)!=g->cmd->base)return EIO;
 }
 return 0;
}

static int
fthd_early68_begin(struct facetimehd_softc *sc,struct fthd_early68_guard *g,
    unsigned int phase,unsigned int detail,uint64_t bytes,
    struct fthd_shm_record43 *r,struct fthd_cmd55_record *cmd)
{
 uint64_t *row;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(g->active || fthd_early68_owner)return EIO;
 if(!sc->sc_video120_active)return 0; /* unchanged direct/private diagnostic path */
 if(fthd_early68_sequence==~0ULL ||
     !bytes || bytes>sc->sc_fwsz || (bytes&3) ||
     (fthd_bulk66_chunk!=2048 && fthd_bulk66_chunk!=4096 && fthd_bulk66_chunk!=16384) ||
     (phase>=103 && phase<=106 ? (r!=NULL || cmd!=NULL || sc->sc_isp_started) :
      (phase!=108 && phase!=109) || !r || !cmd || !r->reserved || r->prepared ||
      r->published || !cmd->reserved || !cmd->published || cmd->completed ||
      !sc->sc_isp_started || !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
      detail<4 || detail>6 || r->end<=r->base || bytes!=r->end-r->base ||
      r->end>sc->sc_fwsz))return EIO;
 memset(g,0,sizeof(*g));g->sc=sc;g->thread=curproc;g->front=sc->sc_active56_front;
 g->fwt=sc->sc_fwt;g->fwh=sc->sc_fwh;g->fwsz=sc->sc_fwsz;
 g->memt=sc->sc_memt;g->memh=sc->sc_memh;g->memsz=sc->sc_memsz;
 g->ispt=sc->sc_ispt;g->isph=sc->sc_isph;g->ispsz=sc->sc_ispsz;
 g->pc=sc->sc_pc;g->tag=sc->sc_tag;g->live=sc->sc_live111;
 for(i=0;i<8;i++)g->queues[i]=sc->sc_queue112[i];
 memcpy(g->channels,sc->sc_channels,sizeof(g->channels));
 g->isp=sc->sc_isp_started;g->irq=sc->sc_irq102_on;g->masked=sc->sc_irq102_masked;
 g->valid=sc->sc_channels_valid;g->num=sc->sc_num_channels;
 g->phase=phase;g->detail=detail;g->quantum=fthd_bulk66_chunk;
 g->record=r;g->cmd=cmd;
 if(r) {
  memcpy(&g->saved_record,r,sizeof(*r));memcpy(&g->saved_cmd,cmd,sizeof(*cmd));
  g->entry=r->entry;g->request=r->request;g->request_tag=r->tag;
 }
 g->active=1;fthd_early68_owner=sc;
 if(fthd_early68_valid(g)){g->active=0;fthd_early68_owner=NULL;return EIO;}
 g->sequence=++fthd_early68_sequence;
 row=fthd_early68_rows[(g->sequence-1)%FTHD_EARLY68_ROWS];
 memset(row,0,12*sizeof(*row));row[0]=g->sequence;row[1]=sc->sc_session124;
 row[2]=phase;row[3]=detail;row[4]=bytes;row[5]=fthd_clock116();
 g->work_begin=fthd_clock116();return 0;
}

static int
fthd_early68_checkpoint(struct fthd_early68_guard *g,uint64_t done)
{
 uint64_t *row,now,begin,end;
 KERNEL_ASSERT_LOCKED();
 if(!g->active || fthd_early68_owner!=g->sc)return EIO;
 row=fthd_early68_rows[(g->sequence-1)%FTHD_EARLY68_ROWS];
 if(row[0]!=g->sequence || done>row[4] || done<row[11])return EIO;
 now=fthd_clock116();if(now<g->work_begin)return EIO;
 if(now-g->work_begin>row[8])row[8]=now-g->work_begin;row[11]=done;
 begin=fthd_clock116();yield();KERNEL_ASSERT_LOCKED();
 row[7]++;
 if(fthd_early68_valid(g))return EIO;
 end=fthd_clock116();if(end<begin)return EIO;
 if(end-begin>row[9])row[9]=end-begin;
 g->work_begin=fthd_clock116();return 0;
}

static void
fthd_early68_end(struct fthd_early68_guard *g,int error)
{
 uint64_t *row,now;
 KERNEL_ASSERT_LOCKED();if(!g->active)return;
 row=fthd_early68_rows[(g->sequence-1)%FTHD_EARLY68_ROWS];now=fthd_clock116();
 if(now>=g->work_begin && now-g->work_begin>row[8])row[8]=now-g->work_begin;
 row[6]=now;row[10]=(uint32_t)error;if(!error)row[11]=row[4];
 g->active=0;fthd_early68_owner=NULL;
}

static int
fthd_early68_status(void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 const size_t bytes=(8+FTHD_EARLY68_ROWS*12)*sizeof(uint64_t);
 uint64_t *snap;int error;
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 if(!oldp){*oldlenp=bytes;return 0;}
 if(*oldlenp<bytes){*oldlenp=bytes;return ENOMEM;}
 snap=malloc(bytes,M_DEVBUF,M_NOWAIT|M_ZERO);if(!snap)return ENOMEM;
 snap[0]=0x45524c593638ULL;snap[1]=1;snap[2]=FTHD_EARLY68_ROWS;snap[3]=12;
 snap[4]=fthd_early68_sequence;snap[5]=fthd_early68_owner!=NULL;
 snap[6]=fthd_bulk66_chunk;snap[7]=fthd_clock116();
 memcpy(snap+8,fthd_early68_rows,sizeof(fthd_early68_rows));
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,bytes);
 free(snap,M_DEVBUF,bytes);return error;
}

/* COLD72: yield only between completed cold steps, before native DMA exists.
 * No hardware delay is shortened. Resource/channel identities and the PCI
 * delivery fence are revalidated before the caller performs its next IO.
 * Close/cancel flags may change, as in EARLY68; existing stage gates own them.
 */
static struct facetimehd_softc *fthd_cold72_owner;
static int
fthd_cold72_pause(struct facetimehd_softc *sc,unsigned int phase,uint32_t point)
{
 struct proc *thread;
 struct facetimehd_softc *front;
 struct fthd_live111 *live,*queues[8];
 struct fthd_channel39 channels[7];
 uint32_t native[32];
 bus_space_tag_t fwt,memt,ispt;
 bus_space_handle_t fwh,memh,isph;
 bus_size_t fwsz,memsz,ispsz;
 pci_chipset_tag_t pc;pcitag_t tag;pcireg_t fence;
 unsigned int i,isp,irq,masked,valid,num;
 uint64_t seq;int error=EIO;
 if(!sc || !sc->sc_run110_registered || !sc->sc_worker133 ||
     !sc->sc_video120_active || sc->sc_session124!=1)return 0;
 if(phase==2 && (!sc->sc_native54_status[5] || sc->sc_dma86))return 0;
 KERNEL_ASSERT_LOCKED();
 if((phase!=1 && phase!=2 && phase!=3) || fthd_cold72_owner || fthd_early68_owner ||
     sc->sc_run110_state!=3 || sc->sc_pending131 || !sc->sc_fw_pending ||
     !sc->sc_native54_status[2] ||
     (phase!=2 ? (!sc->sc_native54_status[3] || sc->sc_native54_status[5]) :
      (sc->sc_native54_status[3] || sc->sc_native54_status[4])) ||
     !sc->sc_mapped || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     !sc->sc_queue112_ready || !sc->sc_live111 || sc->sc_dma86 ||
     sc->sc_dma86_ready || sc->sc_s2_map87_done || sc->sc_dma87_synced ||
     sc->sc_capture88_attempted || sc->sc_start88_published ||
     sc->sc_start88_completed || sc->sc_requeue108_active ||
     sc->sc_stop107_attempted || sc->sc_probe135_armed || sc->sc_irq136_active)
  return EIO;
 for(i=0;i<8;i++)if(!sc->sc_queue112[i])return EIO;
 if(!fthd_irq102_fenced(sc,&fence) || (fence&6)!=6)return EIO;
 thread=curproc;front=sc->sc_active56_front;live=sc->sc_live111;
 fwt=sc->sc_fwt;fwh=sc->sc_fwh;fwsz=sc->sc_fwsz;
 memt=sc->sc_memt;memh=sc->sc_memh;memsz=sc->sc_memsz;
 ispt=sc->sc_ispt;isph=sc->sc_isph;ispsz=sc->sc_ispsz;
 pc=sc->sc_pc;tag=sc->sc_tag;
 isp=sc->sc_isp_started;irq=sc->sc_irq102_on;masked=sc->sc_irq102_masked;
 valid=sc->sc_channels_valid;num=sc->sc_num_channels;
 memcpy(native,sc->sc_native54_status,sizeof(native));
 memcpy(channels,sc->sc_channels,sizeof(channels));
 for(i=0;i<8;i++)queues[i]=sc->sc_queue112[i];
 seq=phase==3?0:fthd_lat64_begin(sc,204,point,phase);fthd_cold72_owner=sc;
 yield();KERNEL_ASSERT_LOCKED();
 if(fthd_cold72_owner!=sc || curproc!=thread || !sc->sc_run110_registered ||
     !sc->sc_worker133 || !sc->sc_video120_active || sc->sc_session124!=1 ||
     sc->sc_run110_state!=3 || sc->sc_pending131 || !sc->sc_fw_pending ||
     !sc->sc_mapped || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     sc->sc_fwt!=fwt || sc->sc_fwh!=fwh || sc->sc_fwsz!=fwsz ||
     sc->sc_memt!=memt || sc->sc_memh!=memh || sc->sc_memsz!=memsz ||
     sc->sc_ispt!=ispt || sc->sc_isph!=isph || sc->sc_ispsz!=ispsz ||
     sc->sc_pc!=pc || sc->sc_tag!=tag || sc->sc_active56_front!=front ||
     !sc->sc_queue112_ready || sc->sc_live111!=live || sc->sc_dma86 ||
     sc->sc_dma86_ready || sc->sc_s2_map87_done || sc->sc_dma87_synced ||
     sc->sc_capture88_attempted || sc->sc_start88_published ||
     sc->sc_start88_completed || sc->sc_requeue108_active ||
     sc->sc_stop107_attempted || sc->sc_probe135_armed || sc->sc_irq136_active ||
     (unsigned int)sc->sc_isp_started!=isp ||
     (unsigned int)sc->sc_irq102_on!=irq || (unsigned int)sc->sc_irq102_masked!=masked ||
     (unsigned int)sc->sc_channels_valid!=valid || sc->sc_num_channels!=num ||
     memcmp(native,sc->sc_native54_status,sizeof(native)) ||
     memcmp(channels,sc->sc_channels,sizeof(channels)))goto out;
 for(i=0;i<8;i++)if(sc->sc_queue112[i]!=queues[i])goto out;
 /* No hardware access before the retained mapping/identity checks above. */
 if(!fthd_irq102_fenced(sc,&fence) || (fence&6)!=6)goto out;
 error=0;
out:
 if(fthd_cold72_owner==sc)fthd_cold72_owner=NULL;
 if(seq)fthd_lat64_end(seq,error);
 return error;
}

static void
fthd_run110(struct device *self)
{
	struct facetimehd_softc *sc = (struct facetimehd_softc *)self;
	u_char *data = NULL;
	size_t length = 0, rounded, off;
	uint32_t expected, actual;
	int error;
 uint64_t lat67_pass=0;
 struct fthd_early68_guard early68={0};

	if (!sc->sc_fw_pending)
		return;
 if(sc->sc_video120_active) {
  error=fthd_native54_prepare(sc);
  if(error)goto out;
 }
	FTHD_CAM3_VOID(sc, (fthd_link99(sc, "mountroot-enter")));

	error = FTHD_CAM3_INT(sc, (loadfirmware("facetimehd/firmware.bin", &data, &length)));
	if (error != 0) {
		printf("%s: could not load facetimehd/firmware.bin: error %d\n", self->dv_xname, error);
		goto out;
	}
	printf("%s: loaded %lu bytes of ISP firmware\n", self->dv_xname, (unsigned long)length);
	if (length == 0 || length > 0x800000 || !sc->sc_fw_mapped) {
		error = EINVAL;
		printf("%s: invalid ISP firmware size or mapping\n", self->dv_xname);
		goto out;
	}
	rounded = (length + 3) & ~(size_t)3;
	if (rounded > sc->sc_fwsz) {
		error = EINVAL;
		goto out;
	}
	if (self->dv_cfdata->cf_flags >= 30 && !sc->sc_native54_status[5]) {
		error = FTHD_CAM3_INT(sc, (fthd_ddr31_test(sc)));
		if (error != 0)
			goto out;
	}

 error=fthd_early68_begin(sc,&early68,103,0,rounded,NULL,NULL);
 if(error)goto out;
 lat67_pass=fthd_lat64_begin(sc,103,0,rounded);
	for (off = 0; off < rounded; off += 4) {
  if(early68.active && off && !(off%early68.quantum)) {
   error=fthd_early68_checkpoint(&early68,off);if(error)goto out;
  }

		bus_space_write_4(sc->sc_fwt, sc->sc_fwh, off, fthd_fw_word(data, length, off));
	}
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, 0, rounded,
	    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 fthd_early68_end(&early68,0);
 fthd_lat64_end(lat67_pass,0);lat67_pass=0;

 error=fthd_early68_begin(sc,&early68,104,0,rounded,NULL,NULL);
 if(error)goto out;
 lat67_pass=fthd_lat64_begin(sc,104,0,rounded);
	for (off = 0; off < rounded; off += 4) {
  if(early68.active && off && !(off%early68.quantum)) {
   error=fthd_early68_checkpoint(&early68,off);if(error)goto out;
  }

		expected = fthd_fw_word(data, length, off);
		actual = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);
		if (actual != expected) {
			printf("%s: ISP firmware verification failed at %#lx (expected %08x, read %08x, xor %08x)\n", self->dv_xname, (unsigned long)off, expected, actual, expected ^ actual);
			error = EIO;
			goto out;
		}
	}
 fthd_early68_end(&early68,0);
 fthd_lat64_end(lat67_pass,0);lat67_pass=0;

	if (self->dv_cfdata->cf_flags >= 23) {
		FTHD_CAM3_VOID(sc, (fthd_link99(sc, "before-power")));
		error = FTHD_CAM3_INT(sc, (self->dv_cfdata->cf_flags >= 91 ? fthd_power92(sc) : fthd_cmpe24(sc)));
		FTHD_CAM3_VOID(sc, (fthd_link99(sc, "after-power")));
		if (error != 0)
			goto out;
		if (self->dv_cfdata->cf_flags >= 99) {
			sc->sc_aspm100_ready = 1;
			error = FTHD_CAM3_INT(sc, (fthd_aspm100(sc)));
			FTHD_CAM3_VOID(sc, (fthd_link99(sc, "after-post-CMPE-disable")));
			if (error != 0)
				goto out;
		}

		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, 0, rounded, BUS_SPACE_BARRIER_READ);
  error=fthd_early68_begin(sc,&early68,105,0,rounded,NULL,NULL);
 if(error)goto out;
 lat67_pass=fthd_lat64_begin(sc,105,0,rounded);
		for (off = 0; off < rounded; off += 4) {
  if(early68.active && off && !(off%early68.quantum)) {
   error=fthd_early68_checkpoint(&early68,off);if(error)goto out;
  }

			expected = fthd_fw_word(data, length, off);
			actual = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);
			if (actual != expected) {
				error = EIO;
				goto out;
			}
		}
  fthd_early68_end(&early68,0);
 fthd_lat64_end(lat67_pass,0);lat67_pass=0;
	}
	if (self->dv_cfdata->cf_flags >= 24) {
		/* STAGE92 already checked D0 before CMPE; retain firmware reverify. */
		error = FTHD_CAM3_INT(sc, (self->dv_cfdata->cf_flags >= 91 ? 0 : fthd_pm25(sc)));
		if (error != 0)
			goto out;

		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, 0, rounded, BUS_SPACE_BARRIER_READ);
  error=fthd_early68_begin(sc,&early68,106,0,rounded,NULL,NULL);
 if(error)goto out;
 lat67_pass=fthd_lat64_begin(sc,106,0,rounded);
		for (off = 0; off < rounded; off += 4) {
  if(early68.active && off && !(off%early68.quantum)) {
   error=fthd_early68_checkpoint(&early68,off);if(error)goto out;
  }

			expected = fthd_fw_word(data, length, off);
			actual = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);
			if (actual != expected) {
				error = EIO;
				goto out;
			}
		}
  fthd_early68_end(&early68,0);
 fthd_lat64_end(lat67_pass,0);lat67_pass=0;
	}
	if (self->dv_cfdata->cf_flags >= 25)
		error = FTHD_CAM3_INT(sc, (fthd_isp26_prepare(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 26)
		error = FTHD_CAM3_INT(sc, (fthd_isp27_start(sc)));
	FTHD_CAM3_VOID(sc, (fthd_link99(sc, "after-ISP-start")));
	if (error == 0 && self->dv_cfdata->cf_flags >= 27)
		error = FTHD_CAM3_INT(sc, (fthd_isp28_params(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 28)
		error = FTHD_CAM3_INT(sc, (fthd_isp29_layout(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 31)
		error = FTHD_CAM3_INT(sc, (fthd_args32(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 32)
		error = FTHD_CAM3_INT(sc, (fthd_reply33(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 33)
		error = FTHD_CAM3_INT(sc, (fthd_second34(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags == 34)
		error = FTHD_CAM3_INT(sc, (fthd_channels35(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 35)
		error = FTHD_CAM3_INT(sc, (fthd_channels36(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 37)
		error = FTHD_CAM3_INT(sc, (fthd_magic38(sc)));
	/* Linux fthd_hw_init: fthd_irq_enable after isp_init, before CMD_START. */
	if (error == 0 && self->dv_cfdata->cf_flags >= 101)
		error = FTHD_CAM3_INT(sc, (fthd_irq102_enable(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 38)
		error = FTHD_CAM3_INT(sc, (fthd_snapshot39(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 39)
		error = FTHD_CAM3_INT(sc, (fthd_shmplan40(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 40)
		error = FTHD_CAM3_INT(sc, (fthd_shmprep41(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 41)
		error = FTHD_CAM3_INT(sc, (fthd_shmreply42(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 42)
		error = FTHD_CAM3_INT(sc, (fthd_shmsecond43(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 43)
		error = FTHD_CAM3_INT(sc, (fthd_shmreply44(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 44)
		error = FTHD_CAM3_INT(sc, (fthd_shmthird45(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 45)
		error = FTHD_CAM3_INT(sc, (fthd_shmreply46(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 46)
		error = FTHD_CAM3_INT(sc, (fthd_shmfourth47(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 47)
		error = FTHD_CAM3_INT(sc, (fthd_shmreply48(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 48)
		error = FTHD_CAM3_INT(sc, (fthd_snapshot49(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 49)
		error = FTHD_CAM3_INT(sc, (fthd_terminal50(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 50)
		error = FTHD_CAM3_INT(sc, (fthd_terminal51(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 51)
		error = FTHD_CAM3_INT(sc, (fthd_ioprep52(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 52)
		error = FTHD_CAM3_INT(sc, (fthd_iostart54(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 53)
		error = FTHD_CAM3_INT(sc, (fthd_cmd55(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 54)
		error = FTHD_CAM3_INT(sc, (fthd_cmd55(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 55)
		error = FTHD_CAM3_INT(sc, (fthd_chinfo57(sc, self->dv_cfdata->cf_flags >= 56)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 57)
		error = FTHD_CAM3_INT(sc, (fthd_calibration58(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 58)
		error = FTHD_CAM3_INT(sc, (fthd_setfile59(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 59)
		error = FTHD_CAM3_INT(sc, (fthd_camconfig61(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 60)
		error = FTHD_CAM3_INT(sc, (fthd_camconfig61(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 61)
		error = FTHD_CAM3_INT(sc, (fthd_selectcrop63(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 62)
		error = FTHD_CAM3_INT(sc, (fthd_selectcrop63(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 63)
		error = FTHD_CAM3_INT(sc, (fthd_output65(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 64)
		error = FTHD_CAM3_INT(sc, (fthd_output65(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 65)
		error = FTHD_CAM3_INT(sc, (fthd_batch69(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 66)
		error = FTHD_CAM3_INT(sc, (fthd_batch69(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 67)
		error = FTHD_CAM3_INT(sc, (fthd_batch69(sc, 2)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 68)
		error = FTHD_CAM3_INT(sc, (fthd_batch69(sc, 3)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 69)
		error = FTHD_CAM3_INT(sc, (fthd_batch73(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 70)
		error = FTHD_CAM3_INT(sc, (fthd_batch73(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 71)
		error = FTHD_CAM3_INT(sc, (fthd_batch73(sc, 2)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 72)
		error = FTHD_CAM3_INT(sc, (fthd_batch73(sc, 3)));
	FTHD_CAM3_VOID(sc, (fthd_link99(sc, "before-pipeline11")));
	if (error == 0 && self->dv_cfdata->cf_flags >= 73)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 0)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 74)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 1)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 75)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 2)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 76)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 3)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 77)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 4)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 78)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 5)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 79)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 6)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 80)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 7)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 81)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 8)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 82 && self->dv_cfdata->cf_flags != 103)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 9)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 83 && self->dv_cfdata->cf_flags != 103)
		error = FTHD_CAM3_INT(sc, (fthd_prestart84(sc, 10)));

	FTHD_CAM3_VOID(sc, (fthd_link99(sc, "after-pipeline11")));
	if (error == 0 && self->dv_cfdata->cf_flags >= 84)
		error = FTHD_CAM3_INT(sc, (fthd_dma85(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 86)
		error = FTHD_CAM3_INT(sc, (fthd_s2_map87(sc)));
	if (error == 0 && self->dv_cfdata->cf_flags >= 87) {
		FTHD_CAM3_VOID(sc, (fthd_link99(sc, "before-CH_START")));
		if (self->dv_cfdata->cf_flags >= 97)
			error = FTHD_CAM3_INT(sc, (fthd_aspm98_check(sc, "before-CH_START")));
		if (error == 0) error = FTHD_CAM3_INT(sc, (fthd_capture88(sc)));
		if (error == 0) sc->sc_run110_initial=1;
		if (error == 0) error = FTHD_CAM3_INT(sc, (fthd_requeue108(sc)));
		if (error == 0) error = FTHD_CAM3_INT(sc, (fthd_stop107(sc)));
		if (self->dv_cfdata->cf_flags >= 88) fthd_snapshot89(sc);
		/* Preserve the original capture error, including after late returns. */
		if (error && !sc->sc_requeue108_attempted && !sc->sc_stop107_attempted && self->dv_cfdata->cf_flags >= 95) {
			(void)FTHD_CAM3_INT(sc, (fthd_debug96(sc)));
		}
	}
out:
 fthd_early68_end(&early68,error);
 if(lat67_pass)fthd_lat64_end(lat67_pass,error);

 if (self->dv_cfdata->cf_flags >= 101)
  if (fthd_irq102_disable(sc, "postroot-exit") && !error) error=EIO;
 if (sc->sc_irq102_disable_ok) fthd_snapshot105(sc);

 FTHD_CAM3_VOID(sc, (fthd_link99(sc, "postroot-exit")));
	if (self->dv_cfdata->cf_flags >= 97 && sc->sc_aspm98_done) {
		int link_error = FTHD_CAM3_INT(sc, (fthd_aspm98_check(sc, "postroot-exit")));

		if (error == 0) error = link_error;
	}

	if (self->dv_cfdata->cf_flags >= 76)
		FTHD_CAM3_VOID(sc, (fthd_diag75d(sc, error ? "BATCH84G_ERROR" : "BATCH84G_DONE")));
	if (data != NULL)
		free(data, M_DEVBUF, length);
	if (sc->sc_isp_mapped && !sc->sc_isp_started) {
		bus_space_unmap(sc->sc_ispt, sc->sc_isph, sc->sc_ispsz);
		sc->sc_isp_mapped = 0;
	}
	if (sc->sc_fw_mapped && !sc->sc_isp_started) {
		bus_space_unmap(sc->sc_fwt, sc->sc_fwh, sc->sc_fwsz);
		sc->sc_fw_mapped = 0;
	}
	sc->sc_fw_pending = 0;
	sc->sc_run110_error = error;

	if (error)
		printf("%s: %s failed: error %d\n", self->dv_xname, self->dv_cfdata->cf_flags >= 23 ? "ISP initialization" : "firmware transfer", error);
}

/* Supplied Linux isp_acpi_set_power(...,1), followed by mdelay(20).
 * Require an INTEGER zero, as Linux does; do not coerce another AML type.
 * No PCI D-state write and no sensor/ISP execution in this stage.
 */
static int
fthd_cmpe24(struct facetimehd_softc *sc)
{
	struct aml_node *node;
	struct aml_value arg, result;
	int rc, error;

	if (acpi_softc == NULL) {
		return ENXIO;
	}
	node = acpi_find_pci(sc->sc_pc, sc->sc_tag);
	if (node == NULL) {
		return ENXIO;
	}
	(void)(aml_nodename(node));
	memset(&arg, 0, sizeof(arg));
	memset(&result, 0, sizeof(result));
	arg.type = AML_OBJTYPE_INTEGER;
	arg.v_integer = 1;

	fthd_link99(sc, "before-CMPE");
	rc = aml_evalname(acpi_softc, node, "CMPE", 1, &arg, &result);
	fthd_link99(sc, "after-CMPE");

	error = 0;
	if (rc != 0 || result.type != AML_OBJTYPE_INTEGER)
		error = EIO;
	else {
		if (result.v_integer != 0)
			error = EIO;
	}
	aml_freevalue(&result);
	if (error != 0) {
		return error;
	}
	if (sc->sc_dev.dv_cfdata->cf_flags >= 91) {
		delay(100000);
	} else {
		delay(20000);
	}

	return 0;
}

/* Observe PMCSR only; a non-D0 device requires a separate transition test.
 * Reading both sides of the requested delay is not continuous monitoring.
 */
static int
fthd_pm25(struct facetimehd_softc *sc)
{
	int cap;
	pcireg_t value;

	if (!pci_get_capability(sc->sc_pc, sc->sc_tag, PCI_CAP_PWRMGMT, &cap, NULL)) {
		return ENXIO;
	}
	if (cap < 0x40 || cap > 0xf8 || (cap & 3) != 0) {
		return EIO;
	}

	value = pci_conf_read(sc->sc_pc, sc->sc_tag, cap + PCI_PMCSR);

	if (value == 0xffffffff || (value & 3) != 0) {
		return EIO;
	}

	delay(10000);

	value = pci_conf_read(sc->sc_pc, sc->sc_tag, cap + PCI_PMCSR);

	if (value == 0xffffffff || (value & 3) != 0) {
		return EIO;
	}

	return 0;
}

/* STAGE92: D0 observation and 10ms delay precede CMPE(1)/100ms.
 * No PCI power-state write; fail closed on PM/AML failure.
 */
static int
fthd_power92(struct facetimehd_softc *sc)
{
 int error;
 if(sc->sc_dev.dv_cfdata->cf_flags < 91) return EINVAL;

 error=fthd_pm25(sc);
 if(error) {
  return error;
 }
 if(sc->sc_native54_status[5] && !sc->sc_native54_status[4]) {
  delay(100000);return 0;
 }
 if(sc->sc_cam30_done) {
  /* CAM30 both arms: GPIO/PCI preparation already checked before DDR/FW.
   * Never re-enter the firmware CMPE polling loop after the bounded attempt. */

  delay(100000);return 0;
 }
 error=fthd_cmpe24(sc);
 if(error) {
  return error;
 }

 return 0;
}

/* Reserve ISP mapping during attach; writes happen only after postroot gates. */
static int
fthd_isp26_map(struct facetimehd_softc *sc, struct pci_attach_args *pa)
{
	bus_addr_t base;
	pcireg_t raw, type;

	raw = pci_conf_read(pa->pa_pc, pa->pa_tag, 0x20);
	type = PCI_MAPREG_TYPE_MEM | PCI_MAPREG_MEM_TYPE_64BIT;
	if ((raw & (PCI_MAPREG_TYPE_MASK | PCI_MAPREG_MEM_TYPE_MASK)) != type)
		return EIO;

	if (pci_mapreg_map(pa, 0x20, type, 0, &sc->sc_ispt, &sc->sc_isph,
	    &base, &sc->sc_ispsz, 0xc4000) != 0)
		return EIO;
	sc->sc_isp_mapped = 1;

	if (sc->sc_ispsz < 0xc3020) {
		bus_space_unmap(sc->sc_ispt, sc->sc_isph, sc->sc_ispsz);
		sc->sc_isp_mapped = 0;
		return EIO;
	}
	return 0;
}

static void
fthd_isp26_write(struct facetimehd_softc *sc, bus_size_t off, uint32_t value)
{
	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, off, value);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, off, 4, BUS_SPACE_BARRIER_WRITE);
}

/* Linux isp_init pre-start sequence: 8 control words, IRQ clear, 32 pairs.
 * No read of write-one-to-clear IRQ_CLEAR. No start register writes.
 */
static int
fthd_isp26_prepare(struct facetimehd_softc *sc)
{
	bus_size_t off;
	uint32_t value;
	unsigned int differences = 0;

	if (!sc->sc_isp_mapped || sc->sc_ispsz < 0xc3020)
		return ENXIO;

	for (off = 0xc3000; off <= 0xc301c; off += 4)
		fthd_isp26_write(sc, off, 0);
	fthd_isp26_write(sc, 0x41024, 0xffffffff);
	for (off = 0x128; off <= 0x220; off += 8) {
		fthd_isp26_write(sc, off, 0xffffffff);
		fthd_isp26_write(sc, off + 4, 0);
	}
	for (off = 0xc3000; off <= 0xc301c; off += 4) {
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, off, 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, off);

		if (value == 0xffffffff)
			return EIO;
		if (value != 0)
			differences++;
	}

	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41000, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0x41000);

	if (value == 0xffffffff)
		return EIO;

	return 0;
}

/* Stop after wake observation: no IPC handshake, IRQ enable or host DMA.
 * Once a start write is attempted, retain mappings and refuse detach.
 * A timeout is not evidence that the ISP stopped.
 */
static int
fthd_isp27_start(struct facetimehd_softc *sc)
{
	uint32_t value;
	unsigned int i;

	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41000, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0x41000);

	if (value == 0xffffffff || (value & 0xf0) != 0) {
		return EIO;
	}
	sc->sc_isp_started = 1;

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x40008, 0x80000000);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x40008, 4, BUS_SPACE_BARRIER_WRITE);

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x40004, 1);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x40004, 4, BUS_SPACE_BARRIER_WRITE);

	for (i = 0; i < 1000; i++) {
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41000, 4, BUS_SPACE_BARRIER_READ);
		value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0x41000);

		if (value == 0xffffffff) {
			return EIO;
		}
		if ((value & 0xf0) != 0) {
			return 0;
		}
		if (i != 999)
			delay(10000);
	}

	return EIO;
}

/* Supplied Linux isp_init: acknowledge wake, then inspect firmware requests.
 * No allocator or host reply in this diagnostic stage.
 */
static int
fthd_isp28_params(struct facetimehd_softc *sc)
{
	static const bus_size_t offsets[] = { 0xc3000, 0xc3004, 0xc300c };
	uint32_t values[3], queue_size, heap_effective;
	unsigned int i;

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41024, 0xffffffff);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41024, 4, BUS_SPACE_BARRIER_WRITE);

	for (i = 0; i < 3; i++) {
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, offsets[i], 4,
		    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
		values[i] = bus_space_read_4(sc->sc_ispt, sc->sc_isph, offsets[i]);
		if (sc->sc_cam11_active) {
			sc->sc_cam11_raw[i] = values[i];
			sc->sc_cam11_read_count = i + 1;
		}

		if (values[i] == 0xffffffff) {
			return EIO;
		}
	}
	if (values[0] > 32) {
		return EIO;
	}
	queue_size = values[1] + 1;
	if (values[2] > 0x400000) {
		return EIO;
	}
	heap_effective = values[2] == 0 ? 0 : values[2] < 0x1000 ? 0x1000 : values[2];
	sc->sc_num_channels = values[0];
	sc->sc_queue_bytes = queue_size;
	sc->sc_heap_bytes = heap_effective;

	return 0;
}

/* Layout only. 4KiB object starts match supplied x86 Linux allocation.
 * End addresses are exclusive; no size_aligned (end-start) ambiguity.
 * 16MiB is a diagnostic policy budget, not measured DDR capacity.
 */
static int
fthd_isp29_layout(struct facetimehd_softc *sc)
{
	uint64_t qstart, qend, hstart, hend, astart, aend, need;
	const uint64_t budget = 0x1000000;

	if (sc->sc_heap_bytes == 0) {
		return EIO;
	}
	qstart = 0x800000;
	qend = qstart + (uint64_t)sc->sc_queue_bytes;
	hstart = (qend + 0xfff) & ~(uint64_t)0xfff;
	hend = hstart + (uint64_t)sc->sc_heap_bytes;
	astart = (hend + 0xfff) & ~(uint64_t)0xfff;
	aend = astart + 12;
	need = (aend + 0xfff) & ~(uint64_t)0xfff;

	if (sc->sc_queue_bytes == 0 || qend > hstart || hend > astart || need > budget) {
		return EIO;
	}
	if (sc->sc_dev.dv_cfdata->cf_flags >= 29) {
		if (!sc->sc_fw_mapped || need > sc->sc_fwsz) {
			return EIO;
		}
	}
	sc->sc_heap_offset = (bus_size_t)hstart;
	sc->sc_args_offset = (bus_size_t)astart;

	return 0;
}

/* Fixed diagnostic windows based on observed STAGE28-30 layout.
 * Paired low/high windows detect selected aliases at an 8MiB separation.
 * All writes precede reads in each pass. Contents are not restored.
 */
static int
fthd_ddr31_test(struct facetimehd_softc *sc)
{
	static const bus_size_t windows[] = {
		0, 0xb000, 0x200000, 0x30a000, 0x30b000,
		0x800000, 0x80b000, 0xa00000, 0xb0a000, 0xb0b000
	};
	bus_size_t off;
	uint32_t expected, actual;
	unsigned int pass, w, j;

	if (!sc->sc_fw_mapped || sc->sc_fwsz < 0xb0b080 || sc->sc_isp_started)
		return EIO;

	for (pass = 0; pass < 2; pass++) {
		for (w = 0; w < 10; w++) {
			for (j = 0; j < 32; j++) {
				off = windows[w] + j * 4;
				expected = (uint32_t)off ^ 0x5a3cc3a5;
				if (pass != 0)
					expected = ~expected;
				bus_space_write_4(sc->sc_fwt, sc->sc_fwh, off, expected);
			}
			bus_space_barrier(sc->sc_fwt, sc->sc_fwh, windows[w], 128,
			    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
		}
		for (w = 0; w < 10; w++) {
			bus_space_barrier(sc->sc_fwt, sc->sc_fwh, windows[w], 128,
			    BUS_SPACE_BARRIER_READ);
			for (j = 0; j < 32; j++) {
				off = windows[w] + j * 4;
				expected = (uint32_t)off ^ 0x5a3cc3a5;
				if (pass != 0)
					expected = ~expected;
				actual = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);
				if (actual != expected) {
					return EIO;
				}
			}
		}
	}

	return 0;
}

/* Supplied Linux isp_fw_args: three u32 words, 2/0/0.
 * Device-relative offset from validated layout; no pointer/doorbell publish.
 */
static int
fthd_args32(struct facetimehd_softc *sc)
{
	static const uint32_t words[] = { 2, 0, 0 };
	bus_size_t base = sc->sc_args_offset, off;
	uint32_t actual;
	unsigned int i;

	if (!sc->sc_fw_mapped || !sc->sc_isp_started ||
	    base < 0x800000 || (base & 0xfff) != 0 ||
	    base > sc->sc_fwsz || sc->sc_fwsz - base < 12) {
		return EIO;
	}

	for (i = 0; i < 3; i++) {
		off = base + i * 4;

		bus_space_write_4(sc->sc_fwt, sc->sc_fwh, off, words[i]);
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 4, BUS_SPACE_BARRIER_WRITE);
	}
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 12,
	    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
	for (i = 0; i < 3; i++) {
		off = base + i * 4;

		actual = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);

		if (actual != words[i]) {
			return EIO;
		}
	}

	return 0;
}

/* Requested-heap branch of supplied Linux isp_init, stopping before 41020.
 * 0x0f800000 is Linux's advertised remainder of 256MiB, not mapped bytes.
 */
static int
fthd_reply33(struct facetimehd_softc *sc)
{
	static const bus_size_t regs[] = {
		0xc3000, 0xc3004, 0xc3008, 0xc300c, 0xc3010, 0xc3014, 0xc301c
	};
	uint32_t values[7], actual;
	unsigned int i, differences = 0;

	if (!sc->sc_isp_started || !sc->sc_isp_mapped || !sc->sc_fw_mapped ||
	    sc->sc_heap_bytes == 0 || sc->sc_heap_bytes > 0x400000 ||
	    sc->sc_heap_offset < 0x800000 || sc->sc_heap_offset > sc->sc_fwsz ||
	    sc->sc_heap_bytes > sc->sc_fwsz - sc->sc_heap_offset ||
	    sc->sc_args_offset > sc->sc_fwsz || sc->sc_fwsz - sc->sc_args_offset < 12)
		return EIO;
	values[0] = 0;
	values[1] = 0x800000;
	values[2] = 0x800000;
	values[3] = 0x0f800000;
	values[4] = (uint32_t)sc->sc_heap_offset;
	values[5] = sc->sc_heap_bytes;
	values[6] = (uint32_t)sc->sc_args_offset;

	for (i = 0; i < 7; i++) {
		fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, regs[i], values[i]);
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, regs[i], 4, BUS_SPACE_BARRIER_WRITE);
	}
	for (i = 0; i < 7; i++) {
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, regs[i], 4,
		    BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
		actual = bus_space_read_4(sc->sc_ispt, sc->sc_isph, regs[i]);
		if (sc->sc_cam13_active) {
			sc->sc_cam13_reply_raw[i] = actual;
			sc->sc_cam13_reply_count = i + 1;
		}

		if (actual == 0xffffffff) {
			return EIO;
		}
		if (actual != values[i])
			differences++;
	}
	sc->sc_reply_differences = differences;

	return 0;
}

/* Observe second response only; no descriptor-table access or ring setup. */
static int
fthd_second34(struct facetimehd_softc *sc)
{
	uint32_t value, offset;
	unsigned int i;

	if (sc->sc_reply_differences != 0) {
		return EIO;
	}

	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41000, 4,
	    BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
	value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0x41000);
	if (sc->sc_cam13_active) sc->sc_cam13_status = value;

	if (value == 0xffffffff || (value & 0xf0) != 0) {
		return EIO;
	}

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x10);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

	for (i = 0; i < 1000; i++) {
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41000, 4, BUS_SPACE_BARRIER_READ);
		value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0x41000);
		if (sc->sc_cam13_active) sc->sc_cam13_status = value;

		if (value == 0xffffffff) {
			return EIO;
		}
		if ((value & 0xf0) != 0)
			break;
		if (i != 999)
			delay(10000);
	}
	if (i == 1000) {
		return EIO;
	}

	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0xc3000, 4, BUS_SPACE_BARRIER_READ);
	offset = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0xc3000);

	if (offset == 0xffffffff) {
		return EIO;
	}
	sc->sc_table_offset = offset;

	return 0;
}

/* Linux isp_fill_channel_info: 256-byte stride, 80-byte descriptor.
 * This stage only reads the table. Ring offsets are never dereferenced.
 */
static int
fthd_channels35(struct facetimehd_softc *sc)
{
	uint64_t base = sc->sc_table_offset, span, qend;
	uint32_t words[20];
	unsigned int i, j, allones;
	bus_size_t off;

	if (!sc->sc_fw_mapped || sc->sc_num_channels == 0 ||
	    sc->sc_num_channels > 32 || (base & 3) != 0) {
		return EIO;
	}
	span = ((uint64_t)sc->sc_num_channels - 1) * 256 + 80;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;

	if (base < 0x800000 || base > qend || span > qend - base ||
	    base > sc->sc_fwsz || span > sc->sc_fwsz - base) {
		return EIO;
	}
	for (i = 0; i < sc->sc_num_channels; i++) {
		off = (bus_size_t)(base + (uint64_t)i * 256);

		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 80, BUS_SPACE_BARRIER_READ);
		allones = 1;
		for (j = 0; j < 20; j++) {
			words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);
			if (words[j] != 0xffffffff)
				allones = 0;
		}
		if (allones) {
			return EIO;
		}

	}

	return 0;
}

/* STAGE36: strict observed-profile validation; no ring MMIO. */
static int
fthd_channels36(struct facetimehd_softc *sc)
{
	uint64_t base = sc->sc_table_offset, span, qend;
	uint32_t words[20];
	static const char * const required[7] = {
		"TERMINAL", "IO", "DEBUG", "BUF_H2T", "BUF_T2H",
		"SHAREDMALLOC", "IO_T2H"
	};
	static const unsigned int types[7] = { 2, 0, 0, 0, 1, 1, 1 };
	uint64_t starts[7], ends[7], bytes, table_end;
	uint32_t ring_offsets[7], ring_sizes[7];
	struct fthd_channel39 channels[7];
	unsigned int k, seen = 0;
	char name[65];
	unsigned int i, j, c, terminated, sanitized, allones;
	bus_size_t off;

	if (sc->sc_dev.dv_cfdata->cf_flags >= 38)
		sc->sc_channels_valid = 0;
	if (!sc->sc_fw_mapped || sc->sc_num_channels != 7 || (base & 3) != 0) {
		return EIO;
	}
	span = ((uint64_t)sc->sc_num_channels - 1) * 256 + 80;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;

	if (base < 0x800000 || base > qend || span > qend - base ||
	    base > sc->sc_fwsz || span > sc->sc_fwsz - base) {
		return EIO;
	}
	/* Conservative experimental policy: reserve all seven 256-byte slots. */
	table_end = base + (uint64_t)sc->sc_num_channels * 256;
	if (table_end > qend || table_end > sc->sc_fwsz) {
		return EIO;
	}
	for (i = 0; i < sc->sc_num_channels; i++) {
		off = (bus_size_t)(base + (uint64_t)i * 256);

		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 80, BUS_SPACE_BARRIER_READ);
		allones = 1;
		for (j = 0; j < 20; j++) {
			words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);
			if (words[j] != 0xffffffff)
				allones = 0;
		}
		if (allones) {
			return EIO;
		}
		terminated = sanitized = 0;
		for (j = 0; j < 64; j++) {
			c = (words[j / 4] >> ((j % 4) * 8)) & 0xff;
			if (c == 0) {
				terminated = 1;
				break;
			}
			if (c < 0x20 || c > 0x7e || c == 0x22 || c == 0x5c) {
				c = '?';
				sanitized++;
			}
			name[j] = (char)c;
		}
		name[j] = 0;

		if (!terminated || sanitized != 0) {
			return EIO;
		}
		for (k = 0; k < 7; k++)
			if (strcmp(name, required[k]) == 0)
				break;
		if (k == 7 || (seen & (1U << k)) != 0) {
			return EIO;
		}
		/* Types and source range are a gate for this observed firmware profile. */
		if (words[16] != types[k] || words[17] > 3 || words[18] == 0) {
			return EIO;
		}
		seen |= 1U << k;
		ring_offsets[k] = words[19];
		ring_sizes[k] = words[18];
		channels[k].offset = words[19];
		channels[k].size = words[18];
		channels[k].type = words[16];
		channels[k].source = words[17];
		channels[k].index = 0;
		starts[i] = words[19];
		bytes = (uint64_t)words[18] * 64;
		ends[i] = starts[i] + bytes;
		if ((starts[i] & 63) != 0 || starts[i] < 0x800000 ||
		    ends[i] > qend || ends[i] > sc->sc_fwsz ||
		    (starts[i] < table_end && base < ends[i])) {
			return EIO;
		}
		for (j = 0; j < i; j++) {
			if (starts[i] < ends[j] && starts[j] < ends[i]) {
				return EIO;
			}
		}
	}
	if (seen != 0x7f)
		return EIO;

	if (sc->sc_dev.dv_cfdata->cf_flags >= 38) {
		for (i = 0; i < 7; i++)
			sc->sc_channels[i] = channels[i];
		sc->sc_channels_valid = 1;
	}
	/* CAM14 separates validation/cache from the original implicit ring writes. */
	if (sc->sc_cam14_active) {
		return 0;
	}
	if (sc->sc_dev.dv_cfdata->cf_flags >= 36)
		return fthd_rings37(sc, ring_offsets, ring_sizes);
	return 0;
}

/* STAGE37: Linux H2T init order IO, DEBUG, BUF_H2T; no doorbell. */
static int
fthd_rings37(struct facetimehd_softc *sc, const uint32_t *offsets,
    const uint32_t *sizes)
{
	uint64_t total = (uint64_t)sizes[1] + sizes[2] + sizes[3];
	unsigned int k, i, j;
	uint32_t value, expected;
	bus_size_t off;

	/* Additional experiment budget; checked before any ring write. */
	if (total > 4096) {
		return EIO;
	}

	for (k = 1; k <= 3; k++) {
		for (i = 0; i < sizes[k]; i++) {
			off = (bus_size_t)((uint64_t)offsets[k] + (uint64_t)i * 64);
			bus_space_write_4(sc->sc_fwt, sc->sc_fwh, off, 1);
			bus_space_write_4(sc->sc_fwt, sc->sc_fwh, off + 4, 0);
			bus_space_write_4(sc->sc_fwt, sc->sc_fwh, off + 8, 0);
		}
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, offsets[k],
		    (bus_size_t)sizes[k] * 64, BUS_SPACE_BARRIER_WRITE);
	}
	for (k = 1; k <= 3; k++) {
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, offsets[k],
		    (bus_size_t)sizes[k] * 64, BUS_SPACE_BARRIER_READ);
		for (i = 0; i < sizes[k]; i++) {
			off = (bus_size_t)((uint64_t)offsets[k] + (uint64_t)i * 64);
			for (j = 0; j < 3; j++) {
				expected = j == 0 ? 1 : 0;
				value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);
				if (value != expected) {
					return EIO;
				}
			}
		}
	}

	return 0;
}

/* Linux ISP_FW_HEAP_SIZE is 0xc300c, NOT HEAP_SIZE2 at 0xc3014. */
static int
fthd_magic38(struct facetimehd_softc *sc)
{
	uint32_t value = 0xffffffff;
	unsigned int i;

	if (!sc->sc_isp_mapped || !sc->sc_isp_started || sc->sc_ispsz < 0xc3010) {
		return EIO;
	}

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0xc300c, 0x08042006);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0xc300c, 4,
	    BUS_SPACE_BARRIER_WRITE);

	for (i = 0; i < 1000; i++) {
		bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0xc300c, 4,
		    BUS_SPACE_BARRIER_READ);
		value = bus_space_read_4(sc->sc_ispt, sc->sc_isph, 0xc300c);
		if (sc->sc_cam14_active) sc->sc_cam14_magic = value;

		if (value == 0xffffffff) {
			return EIO;
		}
		if (value == 0) {
			return 0;
		}
		if (i != 999)
			delay(10000);
	}

	return EIO;
}

/* Observational only: do not dereference payload addresses or consume entries. */
static int
fthd_snapshot39(struct facetimehd_softc *sc)
{
	const struct fthd_channel39 *ch;
	uint64_t total = 0, end, qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	uint32_t a, req, resp;
	unsigned int k, i, bit0_set, req_nonzero, resp_nonzero, h2t_changed;
	bus_size_t off;

	if (!sc->sc_channels_valid || !sc->sc_fw_mapped || !sc->sc_isp_started) {
		return EIO;
	}
	/* Recheck every cached range and total budget before the first new read. */
	for (k = 0; k < 7; k++) {
		ch = &sc->sc_channels[k];
		end = (uint64_t)ch->offset + (uint64_t)ch->size * 64;
		if (ch->size == 0 || (ch->offset & 63) != 0 ||
		    ch->offset < 0x800000 || end > qend || end > sc->sc_fwsz) {
			return EIO;
		}
		total += ch->size;
	}
	if (total > 4096) {
		return EIO;
	}

	for (k = 0; k < 7; k++) {
		ch = &sc->sc_channels[k];
		bit0_set = req_nonzero = resp_nonzero = h2t_changed = 0;

		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, ch->offset,
		    (bus_size_t)ch->size * 64, BUS_SPACE_BARRIER_READ);
		for (i = 0; i < ch->size; i++) {
			off = (bus_size_t)((uint64_t)ch->offset + (uint64_t)i * 64);
			a = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);
			req = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + 4);
			resp = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + 8);

			if (a == 0xffffffff && req == 0xffffffff && resp == 0xffffffff) {
				return EIO;
			}
			bit0_set += a & 1;
			req_nonzero += req != 0;
			resp_nonzero += resp != 0;
			if (ch->type == 0 && (a != 1 || req != 0 || resp != 0))
				h2t_changed++;
		}
	}

	return 0;
}

/* Plan only: no block access, allocation reply or entry consumption. */
static int
fthd_shmplan40(struct facetimehd_softc *sc)
{
	const struct fthd_channel39 *ch = &sc->sc_channels[5];
	uint32_t sample[2][3];
	uint64_t entry, qend, hend, aend, base, payload, end;
	unsigned int i, j;

	sc->sc_shm_plan_valid = 0;
	if (!sc->sc_channels_valid || !sc->sc_fw_mapped ||
	    !sc->sc_isp_started || ch->type != 1 || ch->index >= ch->size) {
		return EIO;
	}
	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	hend = (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes;
	aend = (uint64_t)sc->sc_args_offset + 12;
	if (entry < 0x800000 || (entry & 3) != 0 || entry + 12 > qend ||
	    entry + 12 > sc->sc_fwsz || qend > sc->sc_fwsz ||
	    sc->sc_heap_offset < qend || hend > sc->sc_fwsz ||
	    sc->sc_args_offset < hend || aend > sc->sc_fwsz) {
		return EIO;
	}
	for (i = 0; i < 2; i++) {
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry,
		    12, BUS_SPACE_BARRIER_READ);
		for (j = 0; j < 3; j++)
			sample[i][j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh,
			    (bus_size_t)entry + j * 4);
	}
	for (j = 0; j < 3; j++) {
		if (sample[0][j] != sample[1][j]) {
			return EIO;
		}
	}
	/* Strict first-allocation profile: flags/address0, size1..1MiB. */
	if (sample[0][0] != 0 || sample[0][1] == 0 ||
	    sample[0][1] > 0x100000 || sample[0][2] == 0xffffffff) {
		return EIO;
	}
	base = (aend + 0xfff) & ~(uint64_t)0xfff;
	payload = base + 64;
	end = payload + sample[0][1];

	if (base < aend || end > sc->sc_fwsz || end > 0x1000000) {
		return EIO;
	}
	sc->sc_shm_entry = (uint32_t)entry;
	sc->sc_shm_request = sample[0][1];
	sc->sc_shm_tag = sample[0][2];
	sc->sc_shm_base = (uint32_t)base;
	sc->sc_shm_payload = (uint32_t)payload;
	sc->sc_shm_end = (uint32_t)end;
	sc->sc_shm_plan_valid = 1;

	return 0;
}

static int
fthd_shmcheck41(struct facetimehd_softc *sc, const char *phase)
{
	uint32_t words[3];
	unsigned int j;

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, sc->sc_shm_entry, 12,
	    BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh,
		    sc->sc_shm_entry + j * 4);

	if (words[0] != 0 || words[1] != sc->sc_shm_request ||
	    words[2] != sc->sc_shm_tag) {
		return EIO;
	}
	return 0;
}

static int
fthd_shmprep41(struct facetimehd_softc *sc)
{
	uint64_t base = sc->sc_shm_base, end = sc->sc_shm_end;
	uint64_t entry, qend, hend, aend;
	bus_size_t off, bytes;
	uint32_t value;
	int error;

	sc->sc_shm_prepared = 0;
	entry = (uint64_t)sc->sc_channels[5].offset +
	    (uint64_t)sc->sc_channels[5].index * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	hend = (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes;
	aend = (uint64_t)sc->sc_args_offset + 12;
	if (!sc->sc_shm_plan_valid || !sc->sc_channels_valid ||
	    !sc->sc_fw_mapped || !sc->sc_isp_started ||
	    sc->sc_channels[5].type != 1 ||
	    sc->sc_channels[5].index >= sc->sc_channels[5].size ||
	    entry != sc->sc_shm_entry || entry < 0x800000 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    sc->sc_shm_request == 0 || sc->sc_shm_request > 0x100000 ||
	    (sc->sc_shm_request & 3) != 0 || (base & 0xfff) != 0 ||
	    base < 0x800000 || base < qend || base < hend || base < aend ||
	    (uint64_t)sc->sc_shm_payload != base + 64 ||
	    end != base + 64 + sc->sc_shm_request ||
	    end > sc->sc_fwsz || end > 0x1000000) {
		return EIO;
	}
	error = fthd_shmcheck41(sc, "BEFORE");
	if (error != 0)
		return error;
	bytes = (bus_size_t)(end - base);

	for (off = 0; off < bytes; off += 4)
		bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes,
	    BUS_SPACE_BARRIER_WRITE);

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes,
	    BUS_SPACE_BARRIER_READ);
	for (off = 0; off < bytes; off += 4) {
		value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh,
		    (bus_size_t)base + off);
		if (value != 0) {
			return EIO;
		}
	}

	error = fthd_shmcheck41(sc, "AFTER");
	if (error != 0)
		return error;
	sc->sc_shm_prepared = 1;

	return 0;
}

/* One allocation reply only. Published block is retained, never reused/freed. */
static int
fthd_shmreply42(struct facetimehd_softc *sc)
{
	struct fthd_channel39 *ch = &sc->sc_channels[5];
	uint64_t entry, next_entry, qend, end;
	uint32_t next, published, bell, words[3];
	unsigned int sample, which, j;
	bus_size_t off;
	int error;

	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	next = ch->index + 1;
	if (next >= ch->size)
		next = 0;
	next_entry = (uint64_t)ch->offset + (uint64_t)next * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	end = (uint64_t)sc->sc_shm_base + 64 + sc->sc_shm_request;
	if (!sc->sc_channels_valid || !sc->sc_shm_plan_valid ||
	    !sc->sc_shm_prepared || sc->sc_shm_reply_started ||
	    sc->sc_shm_published || sc->sc_shm_outstanding ||
	    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
	    sc->sc_ispsz < 0x41024 || ch->type != 1 || ch->source > 3 ||
	    ch->size == 0 || ch->index >= ch->size || entry != sc->sc_shm_entry ||
	    entry < 0x800000 || next_entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    next_entry + 12 > qend || next_entry + 12 > sc->sc_fwsz ||
	    sc->sc_shm_request == 0 || sc->sc_shm_request > 0x100000 ||
	    (sc->sc_shm_payload & 3) != 0 ||
	    (uint64_t)sc->sc_shm_payload != (uint64_t)sc->sc_shm_base + 64 ||
	    end != sc->sc_shm_end || end > sc->sc_fwsz || end > 0x1000000 ||
	    sc->sc_shm_base < qend ||
	    sc->sc_shm_base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
	    sc->sc_shm_base < (uint64_t)sc->sc_args_offset + 12) {
		return EIO;
	}

	error = fthd_shmcheck41(sc, "REPLY42");
	if (error != 0)
		return error;
	published = sc->sc_shm_payload | 1;
	bell = 0x10U << ch->source;
	/* From here, never retry or re-zero this block. */
	sc->sc_shm_reply_started = 1;
	sc->sc_shm_prepared = 0;

	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 4, 0);
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 8, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);

	/* Mark ownership conservatively before the device-visible store. */
	sc->sc_shm_outstanding = 1;
	sc->sc_shm_published = 1;
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, published);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);
	ch->index = next;

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, bell);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4,
	    BUS_SPACE_BARRIER_WRITE);

	for (sample = 0; sample < 2; sample++) {
		if (sample == 1) {
			delay(10000);
		}
		for (which = 0; which < 2; which++) {
			off = (bus_size_t)(which == 0 ? entry : next_entry);

			bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 12, BUS_SPACE_BARRIER_READ);
			for (j = 0; j < 3; j++)
				words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);

			if (words[0] == 0xffffffff && words[1] == 0xffffffff && words[2] == 0xffffffff) {
				return EIO;
			}
		}
	}

	return 0;
}

/* Two-record experimental ledger, not a general allocator or free handler. */
static int
fthd_shmsecond43(struct facetimehd_softc *sc)
{
	const struct fthd_channel39 *ch = &sc->sc_channels[5];
	struct fthd_shm_record43 *first = &sc->sc_shm_records[0];
	struct fthd_shm_record43 *second = &sc->sc_shm_records[1];
	uint64_t entry, qend, hend, aend, base, payload, end;
	uint32_t words[2][3], after[3], value;
	bus_size_t off, bytes;
	unsigned int i, j;

	if (sc->sc_shm_second_attempted || sc->sc_shm_record_count != 0 ||
	    !sc->sc_shm_published || !sc->sc_shm_outstanding ||
	    !sc->sc_channels_valid || !sc->sc_fw_mapped ||
	    !sc->sc_isp_started || ch->type != 1 || ch->index >= ch->size) {
		return EIO;
	}
	sc->sc_shm_second_attempted = 1;
	first->base = sc->sc_shm_base;
	first->payload = sc->sc_shm_payload;
	first->end = sc->sc_shm_end;
	first->entry = sc->sc_shm_entry;
	first->request = sc->sc_shm_request;
	first->tag = sc->sc_shm_tag;
	first->reserved = first->prepared = first->published = 1;
	sc->sc_shm_record_count = 1;

	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	hend = (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes;
	aend = (uint64_t)sc->sc_args_offset + 12;
	if (entry == first->entry || entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    first->base < qend || first->base < hend || first->base < aend ||
	    (uint64_t)first->payload != (uint64_t)first->base + 64 ||
	    (uint64_t)first->end != (uint64_t)first->payload + first->request ||
	    first->end > sc->sc_fwsz || first->end > 0x1000000) {
		return EIO;
	}
	for (i = 0; i < 2; i++) {
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
		for (j = 0; j < 3; j++)
			words[i][j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);
	}
	for (j = 0; j < 3; j++) {
		if (words[0][j] != words[1][j]) {
			return EIO;
		}
	}
	if (words[0][0] != 0 || words[0][1] == 0 || words[0][1] > 0x100000 ||
	    (words[0][1] & 3) != 0 || words[0][2] == 0xffffffff) {
		return EIO;
	}
	base = ((uint64_t)first->end + 0xfff) & ~(uint64_t)0xfff;
	payload = base + 64;
	end = payload + words[0][1];

	if (base < first->end || base < qend || base < hend || base < aend ||
	    end > sc->sc_fwsz || end > 0x1000000) {
		return EIO;
	}
	second->base = (uint32_t)base;
	second->payload = (uint32_t)payload;
	second->end = (uint32_t)end;
	second->entry = (uint32_t)entry;
	second->request = words[0][1];
	second->tag = words[0][2];
	second->reserved = 1;
	second->prepared = second->published = 0;
	sc->sc_shm_record_count = 2;
	bytes = (bus_size_t)(end - base);

	for (off = 0; off < bytes; off += 4)
		bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes, BUS_SPACE_BARRIER_WRITE);

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes, BUS_SPACE_BARRIER_READ);
	for (off = 0; off < bytes; off += 4) {
		value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off);
		if (value != 0) {
			return EIO;
		}
	}

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

	for (j = 0; j < 3; j++) {
		if (after[j] != words[0][j]) {
			return EIO;
		}
	}
	second->prepared = 1;

	return 0;
}

/* Second record publication only; first record is never modified here. */
static int
fthd_shmreply44(struct facetimehd_softc *sc)
{
	struct fthd_channel39 *ch = &sc->sc_channels[5];
	struct fthd_shm_record43 *rec = &sc->sc_shm_records[1];
	const struct fthd_shm_record43 *first = &sc->sc_shm_records[0];
	uint64_t entry, next_entry, qend, end;
	uint32_t next, published, bell, words[3];
	unsigned int sample, which, j;
	bus_size_t off;

	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	next = ch->index + 1;
	if (next >= ch->size)
		next = 0;
	next_entry = (uint64_t)ch->offset + (uint64_t)next * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	end = (uint64_t)rec->base + 64 + rec->request;
	if (!sc->sc_channels_valid || sc->sc_shm_record_count != 2 ||
	    !first->reserved || !first->published || !sc->sc_shm_outstanding ||
	    first->base != sc->sc_shm_base || first->end != sc->sc_shm_end ||
	    first->payload != sc->sc_shm_payload || !sc->sc_shm_published ||
	    !rec->reserved || !rec->prepared || rec->published ||
	    sc->sc_shm_second_reply_started || rec->base < first->end ||
	    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
	    sc->sc_ispsz < 0x41024 || ch->type != 1 || ch->source > 3 ||
	    ch->size == 0 || ch->index >= ch->size || entry != rec->entry ||
	    entry < 0x800000 || next_entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    next_entry + 12 > qend || next_entry + 12 > sc->sc_fwsz ||
	    rec->request == 0 || rec->request > 0x100000 ||
	    (rec->payload & 3) != 0 ||
	    (uint64_t)rec->payload != (uint64_t)rec->base + 64 ||
	    end != rec->end || end > sc->sc_fwsz || end > 0x1000000 ||
	    rec->base < qend ||
	    rec->base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
	    rec->base < (uint64_t)sc->sc_args_offset + 12) {
		return EIO;
	}

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

	if (words[0] != 0 || words[1] != rec->request || words[2] != rec->tag) {
		return EIO;
	}
	published = rec->payload | 1;
	bell = 0x10U << ch->source;
	/* From here, never retry or re-zero this block. */
	sc->sc_shm_second_reply_started = 1;
	rec->prepared = 0;

	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 4, 0);
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 8, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);

	/* Mark ownership conservatively before the device-visible store. */
	rec->published = 1;
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, published);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);
	ch->index = next;

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, bell);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4,
	    BUS_SPACE_BARRIER_WRITE);

	for (sample = 0; sample < 2; sample++) {
		if (sample == 1) {
			delay(10000);
		}
		for (which = 0; which < 2; which++) {
			off = (bus_size_t)(which == 0 ? entry : next_entry);

			bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 12, BUS_SPACE_BARRIER_READ);
			for (j = 0; j < 3; j++)
				words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);

			if (words[0] == 0xffffffff && words[1] == 0xffffffff && words[2] == 0xffffffff) {
				return EIO;
			}
		}
	}

	return 0;
}

/* Third preparation only; no publication, ring advance or doorbell. */
static int
fthd_shmthird45(struct facetimehd_softc *sc)
{
	const struct fthd_channel39 *ch = &sc->sc_channels[5];
	const struct fthd_shm_record43 *previous = &sc->sc_shm_records[1];
	const struct fthd_shm_record43 *first = &sc->sc_shm_records[0];
	struct fthd_shm_record43 *third = &sc->sc_shm_records[2];
	uint64_t entry, qend, hend, aend, base, payload, end;
	uint32_t words[2][3], after[3], value;
	bus_size_t off, bytes;
	unsigned int i, j;

	if (sc->sc_shm_third_attempted || sc->sc_shm_record_count != 2 ||
	    !first->reserved || !first->published ||
	    !previous->reserved || !previous->published ||
	    !sc->sc_shm_second_reply_started ||
	    !sc->sc_shm_published || !sc->sc_shm_outstanding ||
	    !sc->sc_channels_valid || !sc->sc_fw_mapped ||
	    !sc->sc_isp_started || ch->type != 1 || ch->index >= ch->size) {
		return EIO;
	}
	sc->sc_shm_third_attempted = 1;

	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	hend = (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes;
	aend = (uint64_t)sc->sc_args_offset + 12;
	if (entry == first->entry || entry == previous->entry || entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    first->base < qend || first->base < hend || first->base < aend ||
	    (uint64_t)first->payload != (uint64_t)first->base + 64 ||
	    (uint64_t)first->end != (uint64_t)first->payload + first->request ||
	    first->end > previous->base || (previous->base & 0xfff) != 0 ||
	    previous->base < qend || previous->base < hend || previous->base < aend ||
	    (uint64_t)previous->payload != (uint64_t)previous->base + 64 ||
	    (uint64_t)previous->end != (uint64_t)previous->payload + previous->request ||
	    previous->end > sc->sc_fwsz || previous->end > 0x1000000) {
		return EIO;
	}
	for (i = 0; i < 2; i++) {
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
		for (j = 0; j < 3; j++)
			words[i][j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);
	}
	for (j = 0; j < 3; j++) {
		if (words[0][j] != words[1][j]) {
			return EIO;
		}
	}
	if (words[0][0] != 0 || words[0][1] == 0 || words[0][1] > 0x100000 ||
	    (words[0][1] & 3) != 0 || words[0][2] == 0xffffffff) {
		return EIO;
	}
	base = ((uint64_t)previous->end + 0xfff) & ~(uint64_t)0xfff;
	payload = base + 64;
	end = payload + words[0][1];

	if (base < previous->end || base < qend || base < hend || base < aend ||
	    end > sc->sc_fwsz || end > 0x1000000) {
		return EIO;
	}
	third->base = (uint32_t)base;
	third->payload = (uint32_t)payload;
	third->end = (uint32_t)end;
	third->entry = (uint32_t)entry;
	third->request = words[0][1];
	third->tag = words[0][2];
	third->reserved = 1;
	third->prepared = third->published = 0;
	sc->sc_shm_record_count = 3;
	bytes = (bus_size_t)(end - base);

	for (off = 0; off < bytes; off += 4)
		bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes, BUS_SPACE_BARRIER_WRITE);

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes, BUS_SPACE_BARRIER_READ);
	for (off = 0; off < bytes; off += 4) {
		value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off);
		if (value != 0) {
			return EIO;
		}
	}

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

	for (j = 0; j < 3; j++) {
		if (after[j] != words[0][j]) {
			return EIO;
		}
	}
	third->prepared = 1;

	return 0;
}

/* Third publication; earlier allocation records and payloads retained. */
static int
fthd_shmreply46(struct facetimehd_softc *sc)
{
	struct fthd_channel39 *ch = &sc->sc_channels[5];
	struct fthd_shm_record43 *rec = &sc->sc_shm_records[2];
	const struct fthd_shm_record43 *first = &sc->sc_shm_records[0];
	const struct fthd_shm_record43 *second = &sc->sc_shm_records[1];
	uint64_t entry, next_entry, qend, end;
	uint32_t next, published, bell, words[3];
	unsigned int sample, which, j;
	bus_size_t off;

	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	next = ch->index + 1;
	if (next >= ch->size)
		next = 0;
	next_entry = (uint64_t)ch->offset + (uint64_t)next * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	end = (uint64_t)rec->base + 64 + rec->request;
	if (!sc->sc_channels_valid || sc->sc_shm_record_count != 3 ||
	    !first->reserved || !first->published || !sc->sc_shm_outstanding ||
	    !second->reserved || !second->published ||
	    !sc->sc_shm_second_reply_started || first->end > second->base ||
	    (uint64_t)second->payload != (uint64_t)second->base + 64 ||
	    (uint64_t)second->end != (uint64_t)second->payload + second->request ||
	    first->base != sc->sc_shm_base || first->end != sc->sc_shm_end ||
	    first->payload != sc->sc_shm_payload || !sc->sc_shm_published ||
	    !rec->reserved || !rec->prepared || rec->published ||
	    sc->sc_shm_third_reply_started || rec->base < second->end ||
	    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
	    sc->sc_ispsz < 0x41024 || ch->type != 1 || ch->source > 3 ||
	    ch->size == 0 || ch->index >= ch->size || entry != rec->entry ||
	    entry < 0x800000 || next_entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    next_entry + 12 > qend || next_entry + 12 > sc->sc_fwsz ||
	    (rec->base & 0xfff) != 0 || (rec->request & 3) != 0 ||
	    rec->request == 0 || rec->request > 0x100000 ||
	    (rec->payload & 3) != 0 ||
	    (uint64_t)rec->payload != (uint64_t)rec->base + 64 ||
	    end != rec->end || end > sc->sc_fwsz || end > 0x1000000 ||
	    rec->base < qend ||
	    rec->base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
	    rec->base < (uint64_t)sc->sc_args_offset + 12) {
		return EIO;
	}

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

	if (words[0] != 0 || words[1] != rec->request || words[2] != rec->tag) {
		return EIO;
	}
	published = rec->payload | 1;
	bell = 0x10U << ch->source;
	/* From here, never retry or re-zero this block. */
	sc->sc_shm_third_reply_started = 1;
	rec->prepared = 0;

	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 4, 0);
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 8, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);

	/* Mark ownership conservatively before the device-visible store. */
	rec->published = 1;
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, published);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);
	ch->index = next;

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, bell);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4,
	    BUS_SPACE_BARRIER_WRITE);

	for (sample = 0; sample < 2; sample++) {
		if (sample == 1) {
			delay(10000);
		}
		for (which = 0; which < 2; which++) {
			off = (bus_size_t)(which == 0 ? entry : next_entry);

			bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 12, BUS_SPACE_BARRIER_READ);
			for (j = 0; j < 3; j++)
				words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);

			if (words[0] == 0xffffffff && words[1] == 0xffffffff && words[2] == 0xffffffff) {
				return EIO;
			}
		}
	}

	return 0;
}

/* Fourth preparation only; published records and blocks remain untouched. */
static int
fthd_shmfourth47(struct facetimehd_softc *sc)
{
	const struct fthd_channel39 *ch = &sc->sc_channels[5];
	const struct fthd_shm_record43 *previous = &sc->sc_shm_records[2];
	const struct fthd_shm_record43 *prior;
	struct fthd_shm_record43 *fourth = &sc->sc_shm_records[3];
	uint64_t entry, qend, hend, aend, base, payload, end;
	uint32_t words[2][3], after[3], value;
	bus_size_t off, bytes;
	unsigned int i, j;

	if (sc->sc_shm_fourth_attempted || sc->sc_shm_record_count != 3 ||
	    !sc->sc_shm_third_reply_started ||
	    !sc->sc_shm_published || !sc->sc_shm_outstanding ||
	    !sc->sc_channels_valid || !sc->sc_fw_mapped ||
	    !sc->sc_isp_started || ch->type != 1 || ch->index >= ch->size) {
		return EIO;
	}
	sc->sc_shm_fourth_attempted = 1;
	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	hend = (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes;
	aend = (uint64_t)sc->sc_args_offset + 12;
	if (entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz) {
		return EIO;
	}
	for (i = 0; i < 3; i++) {
		prior = &sc->sc_shm_records[i];
		if (!prior->reserved || !prior->published || entry == prior->entry ||
		    (prior->base & 0xfff) != 0 || prior->base < qend ||
		    prior->base < hend || prior->base < aend ||
		    prior->request == 0 || prior->request > 0x100000 ||
		    (uint64_t)prior->payload != (uint64_t)prior->base + 64 ||
		    (uint64_t)prior->end != (uint64_t)prior->payload + prior->request ||
		    prior->end > sc->sc_fwsz || prior->end > 0x1000000 ||
		    (i != 0 && sc->sc_shm_records[i - 1].end > prior->base)) {
			return EIO;
		}
	}
	for (i = 0; i < 2; i++) {
		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
		for (j = 0; j < 3; j++)
			words[i][j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);
	}
	for (j = 0; j < 3; j++) {
		if (words[0][j] != words[1][j]) {
			return EIO;
		}
	}
	if (words[0][0] != 0 || words[0][1] == 0 || words[0][1] > 0x100000 ||
	    (words[0][1] & 3) != 0 || words[0][2] == 0xffffffff) {
		return EIO;
	}
	base = ((uint64_t)previous->end + 0xfff) & ~(uint64_t)0xfff;
	payload = base + 64;
	end = payload + words[0][1];

	if (base < previous->end || base < qend || base < hend || base < aend ||
	    end > sc->sc_fwsz || end > 0x1000000) {
		return EIO;
	}
	fourth->base = (uint32_t)base;
	fourth->payload = (uint32_t)payload;
	fourth->end = (uint32_t)end;
	fourth->entry = (uint32_t)entry;
	fourth->request = words[0][1];
	fourth->tag = words[0][2];
	fourth->reserved = 1;
	fourth->prepared = fourth->published = 0;
	sc->sc_shm_record_count = 4;
	bytes = (bus_size_t)(end - base);

	for (off = 0; off < bytes; off += 4)
		bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes, BUS_SPACE_BARRIER_WRITE);

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base, bytes, BUS_SPACE_BARRIER_READ);
	for (off = 0; off < bytes; off += 4) {
		value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)base + off);
		if (value != 0) {
			return EIO;
		}
	}

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

	for (j = 0; j < 3; j++) {
		if (after[j] != words[0][j]) {
			return EIO;
		}
	}
	fourth->prepared = 1;

	return 0;
}

/* Fourth publication only; all earlier allocations retained. */
static int
fthd_shmreply48(struct facetimehd_softc *sc)
{
	struct fthd_channel39 *ch = &sc->sc_channels[5];
	struct fthd_shm_record43 *rec = &sc->sc_shm_records[3];
	const struct fthd_shm_record43 *first = &sc->sc_shm_records[0];
	const struct fthd_shm_record43 *second = &sc->sc_shm_records[1];
	const struct fthd_shm_record43 *third = &sc->sc_shm_records[2];
	uint64_t entry, next_entry, qend, end;
	uint32_t next, published, bell, words[3];
	unsigned int sample, which, j;
	bus_size_t off;

	entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
	next = ch->index + 1;
	if (next >= ch->size)
		next = 0;
	next_entry = (uint64_t)ch->offset + (uint64_t)next * 64;
	qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	end = (uint64_t)rec->base + 64 + rec->request;
	if (!sc->sc_channels_valid || sc->sc_shm_record_count != 4 ||
	    !first->reserved || !first->published || !sc->sc_shm_outstanding ||
	    !second->reserved || !second->published ||
	    !third->reserved || !third->published ||
	    !sc->sc_shm_third_reply_started || second->end > third->base ||
	    (uint64_t)third->payload != (uint64_t)third->base + 64 ||
	    (uint64_t)third->end != (uint64_t)third->payload + third->request ||
	    !sc->sc_shm_second_reply_started || first->end > second->base ||
	    (uint64_t)second->payload != (uint64_t)second->base + 64 ||
	    (uint64_t)second->end != (uint64_t)second->payload + second->request ||
	    first->base != sc->sc_shm_base || first->end != sc->sc_shm_end ||
	    first->payload != sc->sc_shm_payload || !sc->sc_shm_published ||
	    !rec->reserved || !rec->prepared || rec->published ||
	    sc->sc_shm_fourth_reply_started || rec->base < third->end ||
	    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
	    sc->sc_ispsz < 0x41024 || ch->type != 1 || ch->source > 3 ||
	    ch->size == 0 || ch->index >= ch->size || entry != rec->entry ||
	    entry < 0x800000 || next_entry < 0x800000 || (entry & 63) != 0 ||
	    entry + 12 > qend || entry + 12 > sc->sc_fwsz ||
	    next_entry + 12 > qend || next_entry + 12 > sc->sc_fwsz ||
	    (rec->base & 0xfff) != 0 || (rec->request & 3) != 0 ||
	    rec->request == 0 || rec->request > 0x100000 ||
	    (rec->payload & 3) != 0 ||
	    (uint64_t)rec->payload != (uint64_t)rec->base + 64 ||
	    end != rec->end || end > sc->sc_fwsz || end > 0x1000000 ||
	    rec->base < qend ||
	    rec->base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
	    rec->base < (uint64_t)sc->sc_args_offset + 12) {
		return EIO;
	}

	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
	for (j = 0; j < 3; j++)
		words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

	if (words[0] != 0 || words[1] != rec->request || words[2] != rec->tag) {
		return EIO;
	}
	published = rec->payload | 1;
	bell = 0x10U << ch->source;
	/* From here, never retry or re-zero this block. */
	sc->sc_shm_fourth_reply_started = 1;
	rec->prepared = 0;

	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 4, 0);
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + 8, 0);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);

	/* Mark ownership conservatively before the device-visible store. */
	rec->published = 1;
	bus_space_write_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, published);
	bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12,
	    BUS_SPACE_BARRIER_WRITE);
	ch->index = next;

	fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, bell);
	bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4,
	    BUS_SPACE_BARRIER_WRITE);

	for (sample = 0; sample < 2; sample++) {
		if (sample == 1) {
			delay(10000);
		}
		for (which = 0; which < 2; which++) {
			off = (bus_size_t)(which == 0 ? entry : next_entry);

			bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 12, BUS_SPACE_BARRIER_READ);
			for (j = 0; j < 3; j++)
				words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + j * 4);

			if (words[0] == 0xffffffff && words[1] == 0xffffffff && words[2] == 0xffffffff) {
				return EIO;
			}
		}
	}

	return 0;
}

/* Post-fourth-reply snapshot: cached indexes retained, no payload access. */
static int
fthd_snapshot49(struct facetimehd_softc *sc)
{
	const struct fthd_channel39 *ch;
	uint64_t total = 0, end, qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
	uint32_t a, req, resp;
	unsigned int k, i, bit0_set, req_nonzero, resp_nonzero, h2t_changed;
	unsigned int details, next;
	int interesting;
	bus_size_t off;

	if (!sc->sc_channels_valid || !sc->sc_fw_mapped || !sc->sc_isp_started ||
	    sc->sc_shm_record_count != 4 || !sc->sc_shm_fourth_reply_started) {
		return EIO;
	}
	for (k = 0; k < 4; k++) {
		if (!sc->sc_shm_records[k].reserved || !sc->sc_shm_records[k].published) {
			return EIO;
		}
	}
	/* Recheck every cached range and total budget before the first new read. */
	for (k = 0; k < 7; k++) {
		ch = &sc->sc_channels[k];
		end = (uint64_t)ch->offset + (uint64_t)ch->size * 64;
		if (ch->size == 0 || ch->index >= ch->size ||
		    ch->type > 2 || ch->source > 3 || (ch->offset & 63) != 0 ||
		    ch->offset < 0x800000 || end > qend || end > sc->sc_fwsz) {
			return EIO;
		}
		total += ch->size;
	}
	if (total > 4096) {
		return EIO;
	}

	for (k = 0; k < 7; k++) {
		ch = &sc->sc_channels[k];
		bit0_set = req_nonzero = resp_nonzero = h2t_changed = details = 0;
		next = ch->index + 1;
		if (next >= ch->size)
			next = 0;

		bus_space_barrier(sc->sc_fwt, sc->sc_fwh, ch->offset,
		    (bus_size_t)ch->size * 64, BUS_SPACE_BARRIER_READ);
		for (i = 0; i < ch->size; i++) {
			off = (bus_size_t)((uint64_t)ch->offset + (uint64_t)i * 64);
			a = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off);
			req = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + 4);
			resp = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off + 8);
			interesting = ch->type == 0 ?
			    (a != 1 || req != 0 || resp != 0) :
			    ((a & 1) == 0 || req != 0 || resp != 0);
			if (i < 2 || i == ch->index || i == next ||
			    (interesting && details < 8)) {
				if (interesting)
					details++;
			}

			if (a == 0xffffffff && req == 0xffffffff && resp == 0xffffffff) {
				return EIO;
			}
			bit0_set += a & 1;
			req_nonzero += req != 0;
			resp_nonzero += resp != 0;
			if (ch->type == 0 && (a != 1 || req != 0 || resp != 0))
				h2t_changed++;
		}
	}

	return 0;
}

/* Bounded diagnostic batch. No payload pointers are followed before bounds checks. */
static int
fthd_terminal50(struct facetimehd_softc *sc)
{
 const struct fthd_channel39 *ch = &sc->sc_channels[0];
 const struct fthd_shm_record43 *r;
 struct fthd_term50 *t;
 uint32_t w[3], after[3], value, addr, len, rounded, idx;
 uint64_t entry, end, qend = (uint64_t)0x800000 + sc->sc_queue_bytes;
 unsigned int n, j, k, b, out, bytes = 0;
 int owner;
 uint8_t *data = sc->sc_term_data;
 char *escaped = sc->sc_term_escaped;
 static const char hex[] = "0123456789abcdef";
 if (sc->sc_term_attempted || sc->sc_term_reply_started ||
     !sc->sc_channels_valid || !sc->sc_fw_mapped || !sc->sc_isp_started ||
     sc->sc_shm_record_count != 4 || ch->type != 2 || ch->source != 0 ||
     ch->size == 0 || ch->index >= ch->size || (ch->offset & 63) != 0 ||
     ch->offset < 0x800000 || (uint64_t)ch->offset + (uint64_t)ch->size * 64 > qend ||
     (uint64_t)ch->offset + (uint64_t)ch->size * 64 > sc->sc_fwsz) {
  return EIO;
 }
 sc->sc_term_valid = 0; sc->sc_term_count = 0;
 sc->sc_term_attempted = 1;
 sc->sc_term_start = ch->index;
 idx = ch->index;

 for (n = 0; n < 64 && n < ch->size; n++) {
  entry = (uint64_t)ch->offset + (uint64_t)idx * 64;
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);

  if (w[0] == 0xffffffff && w[1] == 0xffffffff && w[2] == 0xffffffff) {
    return EIO;
  }
  if (w[0] & 1) break;
  addr = w[0] & ~3U; len = w[1]; rounded = (len + 3U) & ~3U;
  if (addr == 0 || len == 0 || len > 512 || bytes + len > 16384) {
    return EIO;
  }
  end = (uint64_t)addr + rounded; owner = -1;
  for (k = 0; k < 4; k++) {
   r = &sc->sc_shm_records[k];
   if (r->reserved && r->published &&
       (uint64_t)r->payload == (uint64_t)r->base + 64 &&
       (uint64_t)r->end == (uint64_t)r->payload + r->request &&
       addr >= r->payload && end <= r->end && end <= sc->sc_fwsz && end <= 0x1000000) { owner = (int)k; break; }
  }
  if (owner < 0) {
    return EIO;
  }

  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, addr, rounded, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < rounded; j += 4) {
   value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, addr + j);
   for (b = 0; b < 4 && j + b < len; b++) data[j+b] = (uint8_t)(value >> (8*b));
  }
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry, 12, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, (bus_size_t)entry + j * 4);
  for (j = 0; j < 3; j++) if (after[j] != w[j]) {
    return EIO;
  }
  for (j = out = 0; j < len; j++) {
   b = data[j];
   if (b == '\\' || b == '"') { escaped[out++] = '\\'; escaped[out++] = (char)b; }
   else if (b == '\n' || b == '\r' || b == '\t') { escaped[out++] = '\\'; escaped[out++] = b == '\n' ? 'n' : b == '\r' ? 'r' : 't'; }
   else if (b >= 32 && b <= 126) escaped[out++] = (char)b;
   else { escaped[out++] = '\\'; escaped[out++] = 'x'; escaped[out++] = hex[b >> 4]; escaped[out++] = hex[b & 15]; }
  }
  escaped[out] = 0;

  t = &sc->sc_term[n]; t->entry = (uint32_t)entry;
  for (j = 0; j < 3; j++) t->words[j] = w[j];
  sc->sc_term_count++; bytes += len;
  if (++idx == ch->size) idx = 0;
 }
 sc->sc_term_valid = 1;

 return 0;
}

/* Linux TERMINAL reply: zero sizes, publish1, advance, source doorbell. */
static int
fthd_terminal51(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch = &sc->sc_channels[0];
 const struct fthd_term50 *t;
 uint32_t words[3], idx, next, bell;
 unsigned int n, j, consumed = 0;
 if (!sc->sc_term_valid || sc->sc_term_reply_started || sc->sc_term_count > 64 ||
     sc->sc_term_count > ch->size || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 2 || ch->source != 0 ||
     ch->index != sc->sc_term_start || ch->index >= ch->size) {
   return EIO;
 }
 sc->sc_term_reply_started = 1;
 idx = ch->index;

 for (n = 0; n < sc->sc_term_count; n++) {
  t = &sc->sc_term[n];
  if ((uint64_t)t->entry != (uint64_t)ch->offset + (uint64_t)idx * 64 ||
      (uint64_t)t->entry + 12 > sc->sc_fwsz ||
      (uint64_t)t->entry + 12 > (uint64_t)0x800000 + sc->sc_queue_bytes ||
      (t->words[0] & 1) != 0) return EIO;
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, t->entry, 12, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < 3; j++) words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, t->entry + j*4);
  for (j = 0; j < 3; j++) if (words[j] != t->words[j]) {
    return EIO;
  }
  if (++idx == ch->size) idx = 0;
 }
 sc->sc_term_valid = 0;
 bell = 0x10U << ch->source;
 for (n = 0; n < sc->sc_term_count; n++) {
  t = &sc->sc_term[n];
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, t->entry, 12, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < 3; j++) words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, t->entry+j*4);
  for (j = 0; j < 3; j++) if (words[j] != t->words[j]) {
    return EIO;
  }
  next = ch->index+1; if (next == ch->size) next = 0;

  bus_space_write_4(sc->sc_fwt, sc->sc_fwh, t->entry+4, 0);
  bus_space_write_4(sc->sc_fwt, sc->sc_fwh, t->entry+8, 0);
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, t->entry, 12, BUS_SPACE_BARRIER_WRITE);
  bus_space_write_4(sc->sc_fwt, sc->sc_fwh, t->entry, 1);
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, t->entry, 12, BUS_SPACE_BARRIER_WRITE);
  ch->index = next; consumed++;
  fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, bell);
  bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);
 }
 {
  bus_size_t off = (bus_size_t)((uint64_t)ch->offset + (uint64_t)ch->index * 64);
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, off, 12, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < 3; j++) words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, off+j*4);

  if (words[0] == 0xffffffff && words[1] == 0xffffffff && words[2] == 0xffffffff) {
    return EIO;
  }
 }

 return 0;
}

/* One boot-time START command. Retain its DDR reservation even on timeout. */
static int
fthd_ioprep52(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 uint64_t high = ((uint64_t)sc->sc_args_offset + 12), base, entry, end;
 uint32_t words[3], value;
 unsigned int i, j;
 if (sc->sc_io_attempted || !sc->sc_term_reply_started ||
     !sc->sc_channels_valid || !sc->sc_fw_mapped || !sc->sc_isp_started ||
     sc->sc_shm_record_count != 4 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || (ch->offset & 63) ||
     ch->offset < 0x800000) return EIO;
 sc->sc_io_attempted = 1;
 for (i = 0; i < 4; i++) {
  if (!sc->sc_shm_records[i].published || !sc->sc_shm_records[i].reserved)
   return EIO;
  if (high < sc->sc_shm_records[i].end) high = sc->sc_shm_records[i].end;
 }
 if (high < ((uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes)) high = ((uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes);
 if (high < (uint64_t)0x800000 + sc->sc_queue_bytes)
  high = (uint64_t)0x800000 + sc->sc_queue_bytes;
 base = (high + 4095) & ~(uint64_t)4095; end = base + 8;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size * 64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size * 64 > (uint64_t)0x800000 + sc->sc_queue_bytes)
  return EIO;

 /* Require the pristine first-use slot; do not overwrite a pending command. */
 for (i = 0; i < 2; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
  for (j = 0; j < 3; j++) words[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
  if (words[0] != 1 || words[1] != 0 || words[2] != 0) {
    return EIO;
  }
 }
 sc->sc_io_base = (uint32_t)base; sc->sc_io_entry = (uint32_t)entry;
 sc->sc_io_index = ch->index; sc->sc_io_reserved = 1;

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base, 0);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+4, 0);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (i = 0; i < 2; i++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+i*4);
  if (value != 0) {  return EIO; }
 }
 sc->sc_io_prepared = 1;

 return 0;
}

static int
fthd_iostart54(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 uint32_t w[3], after[3], hdr[2], v, entry = sc->sc_io_entry;
 unsigned int i, j;
 if (!sc->sc_io_prepared || !sc->sc_io_reserved || sc->sc_io_send_attempted ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->index != sc->sc_io_index || ch->index >= ch->size ||
     (uint64_t)entry != (uint64_t)ch->offset + (uint64_t)ch->index*64 ||
     (uint64_t)entry+12 > sc->sc_fwsz ||
     (uint64_t)entry+12 > (uint64_t)0x800000 + sc->sc_queue_bytes ||
     (sc->sc_io_base & 4095) || sc->sc_io_base < 0x800000 ||
     (uint64_t)sc->sc_io_base+8 > sc->sc_fwsz ||
     (uint64_t)sc->sc_io_base+8 > 0x1000000) return EIO;
 sc->sc_io_send_attempted = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, sc->sc_io_base, 8, BUS_SPACE_BARRIER_READ);
 for (i = 0; i < 2; i++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, sc->sc_io_base+i*4) != 0) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (i = 0; i < 3; i++) w[i] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+i*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, 8);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, 8);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, sc->sc_io_base);
 sc->sc_io_published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  v = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((v & ~3U) != sc->sc_io_base) {
    return EIO;
  }
  if (v & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != sc->sc_io_base) return EIO;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, sc->sc_io_base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) hdr[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, sc->sc_io_base+j*4);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }

 if (hdr[1] != 0) {
   return EIO;
 }
 sc->sc_io_completed = 1;

 return 0;
}

/* Exactly two follow-up commands, with retained independent DDR reservations. */
static int
fthd_cmd55(struct facetimehd_softc *sc, unsigned int which)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r;

 uint64_t base, entry, end;
 uint32_t tx[10] = {0}, rx[10], w[3], after[3], value;
 unsigned int words, opcode, req, resp, i, j;
 if (which > 1) return EIO;

 r = &sc->sc_cmd55[which];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (which == 1 && !sc->sc_cmd55[0].completed)) {
   return EIO;
 }
 r->attempted = 1;
 opcode = which == 0 ? 4 : 3;
 words = which == 0 ? 3 : 10;
 req = words * 4; resp = which == 0 ? 8 : 40;
 tx[1] = opcode;
 if (which == 0) tx[2] = 1;
 base = which == 0 ? (uint64_t)sc->sc_io_base + 8 : sc->sc_cmd55[0].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 if (which == 1 && (!sc->sc_cmd55[0].published || base < sc->sc_cmd55[0].end)) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }
 if (which == 1) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base+8, 32, BUS_SPACE_BARRIER_READ);
  for (j = 2; j < 10; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 if (which == 1) {
  for (j = 0; j < 8; j++) {
   sc->sc_config55[j] = rx[j+2];
  }
 }
 r->completed = 1;

 return 0;
}

/* CH_INFO_GET: Linux packed158-byte payload; aligned MMIO extent168. */
static int
fthd_chinfo57(struct facetimehd_softc *sc, unsigned int publish)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r;

 uint64_t base, entry, end;
 uint32_t tx[42] = {0}, rx[42], w[3], after[3], value;
 unsigned int words, opcode, req, resp, i, j;

 if (publish > 1) return EIO;

 r = &sc->sc_chinfo57;
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_cmd55[0].completed || !sc->sc_cmd55[1].completed)) {
   return EIO;
 }
 r->attempted = 1;
 opcode = 0x10d;
 words = 42;
 req = resp = 166;
 tx[1] = opcode;
 base = sc->sc_cmd55[1].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].reserved ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }
 sc->sc_chinfo_prepared = 1;

 if (!publish) return 0;

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base+8, 160, BUS_SPACE_BARRIER_READ);
 for (j = 2; j < 42; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }

 sc->sc_sensorid0 = rx[6]&0xffff; sc->sc_sensorid1 = rx[8]&0xffff;
 sc->sc_sensor_count = rx[24];

 r->completed = 1;

 return 0;
}

struct fthd_cal58_profile {
 const char *file;
 uint32_t bytes;
};

static const struct fthd_cal58_profile *
fthd_cal58_select(uint32_t id0, uint32_t id1, const char *vendor,
    const char *model)
{
 static const struct fthd_cal58_profile p1571 = { "facetimehd/1571_01XX.dat", 18652 };
 static const struct fthd_cal58_profile p1575 = { "facetimehd/1575_01XX.dat", 18652 };
 static const struct fthd_cal58_profile p1771 = { "facetimehd/1771_01XX.dat", 19040 };
 static const struct fthd_cal58_profile p1874 = { "facetimehd/1874_01XX.dat", 19040 };
 static const struct fthd_cal58_profile p1871 = { "facetimehd/1871_01XX.dat", 19040 };

 if (id1 == 0x0248)
  return (id0 >> 4) == 5 ? &p1575 : &p1571;
 if (id1 != 0x9770)
  return NULL;
 if (vendor && model && strcmp(vendor, "Apple Inc.") == 0 &&
     strncmp(model, "MacBookAir", sizeof("MacBookAir") - 1) == 0)
  return &p1771;
 return id0 == 4 ? &p1874 : &p1871;
}

static int
fthd_cal58_valid(const struct facetimehd_softc *sc)
{
 const struct fthd_cal58_profile *profile;

 profile = fthd_cal58_select(sc->sc_sensorid0, sc->sc_sensorid1, hw_vendor, hw_prod);
 return profile != NULL && sc->sc_cal_length == profile->bytes &&
     (uint64_t)sc->sc_cal_base + sc->sc_cal_length == sc->sc_cal_end;
}

static int
fthd_calibration58(struct facetimehd_softc *sc)
{
 const struct fthd_cal58_profile *profile;
 u_char *data = NULL;
 size_t length = 0, off;
 uint64_t base, end;
 uint32_t expected, value;
 unsigned int j;
 int error = EIO;
 if (sc->sc_cal_attempted || !sc->sc_chinfo57.completed ||
     !sc->sc_chinfo57.reserved || !sc->sc_chinfo57.published ||
     !sc->sc_fw_mapped || !sc->sc_isp_started ||
     sc->sc_sensor_count != 2) {
  printf("%s: unexpected calibration state or sensor profile\n", sc->sc_dev.dv_xname); return EIO;
 }
 profile = fthd_cal58_select(sc->sc_sensorid0, sc->sc_sensorid1, hw_vendor, hw_prod);
 printf("%s: sensor %04x/%04x, vendor %s, model %s, calibration %s\n", sc->sc_dev.dv_xname, sc->sc_sensorid0, sc->sc_sensorid1, hw_vendor ? hw_vendor : "(unknown)", hw_prod ? hw_prod : "(unknown)", profile ? profile->file : "(unsupported)");
 if (profile == NULL)
  return EIO;
 sc->sc_cal_attempted = 1;
 base = ((uint64_t)sc->sc_chinfo57.end + 4095) & ~(uint64_t)4095;
 end = base + profile->bytes;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     base < (uint64_t)sc->sc_args_offset+12 ||
     base < (uint64_t)sc->sc_heap_offset+sc->sc_heap_bytes ||
     base < (uint64_t)0x800000+sc->sc_queue_bytes ||
     base < (uint64_t)sc->sc_io_base+8 || !sc->sc_io_completed ||
     sc->sc_shm_record_count != 4) return EIO;
 for (j = 0; j < 4; j++) if (!sc->sc_shm_records[j].published ||
     !sc->sc_shm_records[j].reserved || base < sc->sc_shm_records[j].end) return EIO;
 for (j = 0; j < 2; j++) if (!sc->sc_cmd55[j].completed ||
     !sc->sc_cmd55[j].reserved || base < sc->sc_cmd55[j].end) return EIO;

 error = loadfirmware(profile->file, &data, &length);
 if (error != 0) {
  printf("%s: could not load calibration %s: error %d\n", sc->sc_dev.dv_xname, profile->file, error); goto out;
 }
 error = EIO;
 if (data == NULL || length != profile->bytes) {
  printf("%s: invalid calibration size %lu (expected %u)\n", sc->sc_dev.dv_xname, (unsigned long)length, profile->bytes); goto out;
 }
 sc->sc_cal_base = (uint32_t)base; sc->sc_cal_end = (uint32_t)end;
 sc->sc_cal_length = (uint32_t)length; sc->sc_cal_reserved = 1;

 for (off = 0; off < length; off += 4) {
  expected = (uint32_t)data[off] | ((uint32_t)data[off+1]<<8) |
      ((uint32_t)data[off+2]<<16) | ((uint32_t)data[off+3]<<24);
  bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+off, expected);
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, length, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);

 for (off = 0; off < length; off += 4) {
  expected = (uint32_t)data[off] | ((uint32_t)data[off+1]<<8) |
      ((uint32_t)data[off+2]<<16) | ((uint32_t)data[off+3]<<24);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+off);
  if (value != expected) {
   printf("%s: calibration verification failed at %#x (read %08x, expected %08x)\n", sc->sc_dev.dv_xname, (uint32_t)off, value, expected); goto out;
  }
 }
 sc->sc_cal_prepared = 1; error = 0;

out:
 if (data != NULL) free(data, M_DEVBUF, length);

 return error;
}

static int
fthd_setfile59(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r;

 uint64_t base, entry, end;
 uint32_t tx[5] = {0}, rx[2], w[3], after[3], value;
 unsigned int words, opcode, req, resp, i, j;

 r = &sc->sc_setfile59;
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 r->attempted = 1;
 opcode = 0x111;
 words = 5;
 req = 20; resp = 8;
 tx[1] = opcode;
 tx[2] = 0; tx[3] = sc->sc_cal_base; tx[4] = sc->sc_cal_length;
 base = sc->sc_cal_end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 r->completed = 1;

 return 0;
}

static int
fthd_camconfig61(struct facetimehd_softc *sc, unsigned int channel)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r;

 uint64_t base, entry, end;
 uint32_t tx[26] = {0}, rx[26], w[3], after[3], value;
 unsigned int words, opcode, req, resp, i, j;

 if (channel > 1 || sc->sc_sensor_count != 2 || !sc->sc_setfile59.completed ||
     !sc->sc_setfile59.reserved || !sc->sc_setfile59.published ||
     (channel == 1 && !sc->sc_cam61[0].completed) || ch->index != 5+channel)
  return EIO;
 r = &sc->sc_cam61[channel];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 r->attempted = 1;
 opcode = 0x106;
 words = 26;
 req = 104; resp = 104;
 tx[1] = opcode;
 if (channel) for (j = 0; j < 24; j++) tx[j+2] = sc->sc_cam_payload61[j];
 tx[3] = channel;
 base = channel == 0 ? sc->sc_setfile59.end : sc->sc_cam61[0].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 if (base < sc->sc_setfile59.end || sc->sc_setfile59.end <= sc->sc_setfile59.base ||
     (channel && (!sc->sc_cam61[0].reserved || !sc->sc_cam61[0].published ||
       sc->sc_cam61[0].end <= sc->sc_cam61[0].base))) return EIO;
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base+8, 96, BUS_SPACE_BARRIER_READ);
 for (j = 2; j < 26; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }

	if (channel >= nitems(fthd_profiles) || rx[3] != channel ||
	    rx[4] != ((fthd_profiles[channel].height << 16) | fthd_profiles[channel].width))
		return EIO;
	sc->sc_cam_sizes[channel] = rx[4];
 for (j = 0; j < 24; j++) sc->sc_cam_payload61[j] = rx[j+2];
 r->completed = 1;

 return 0;
}

/* Center the selected YUYV output in the queried area. */
static int
fthd_crop63_rect(const struct facetimehd_softc *sc, uint32_t size, struct v4l2_rect *r)
{
	uint32_t w = size & 0xffffU, h = size >> 16;

	if (w < fthd_profile(sc)->width || h < fthd_profile(sc)->height)
		return EINVAL;
	r->left = ((w - fthd_profile(sc)->width) / 2) & ~1U;
	r->top = (h - fthd_profile(sc)->height) / 2;
	r->width = fthd_profile(sc)->width;
	r->height = fthd_profile(sc)->height;
	return 0;
}

static int
fthd_crop63_geometry(struct facetimehd_softc *sc, uint32_t size, uint32_t *tx,
    const char *name)
{
	struct v4l2_rect r;

	if (fthd_crop63_rect(sc, size, &r)) {
		return EINVAL;
	}
	tx[3] = r.left;
	tx[4] = r.top;
	tx[5] = r.width;
	tx[6] = r.height;

	return 0;
}

static int
fthd_selectcrop63(struct facetimehd_softc *sc, unsigned int crop)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r;

 uint64_t base, entry, end;
 uint32_t tx[7] = {0}, rx[2], w[3], after[3], saved[3], value;
 unsigned int words, opcode, req, resp, i, j;

 if (crop > 1 || !sc->sc_setfile59.completed || !sc->sc_setfile59.reserved ||
     !sc->sc_setfile59.published || sc->sc_sensor_count != 2 ||
     ch->size != 8 || ch->index != (crop ? 0 : 7)) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cam61[i].completed ||
     !sc->sc_cam61[i].reserved || !sc->sc_cam61[i].published) return EIO;
 if (crop && (!sc->sc_selectcrop63[0].completed ||
     !sc->sc_selectcrop63[0].published || !sc->sc_selectcrop63[0].reserved)) return EIO;
 r = &sc->sc_selectcrop63[crop];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 opcode = crop ? 0x801 : 0x107;
 words = crop ? 7 : 4;
 req = resp = words*4;
 tx[1] = opcode;
	if (!crop)
		tx[3] = 0; /* Experiment: both outputs use sensor config 0. */
	if (crop && fthd_crop63_geometry(sc, sc->sc_cam_sizes[0], tx,
	    "CROP63") != 0)
		return EINVAL;
	r->attempted = 1;
 base = crop ? sc->sc_selectcrop63[0].end : sc->sc_cam61[1].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 if (base < sc->sc_setfile59.end || base < sc->sc_cam61[0].end ||
     base < sc->sc_cam61[1].end || sc->sc_cam61[1].end <= sc->sc_cam61[1].base ||
     (crop && sc->sc_selectcrop63[0].end <= sc->sc_selectcrop63[0].base)) return EIO;
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!crop) {
  if (w[0] != 1 || w[1] != 0 || w[2] != 0) {
    return EIO;
  }
 } else {
  if (entry != sc->sc_io_entry || sc->sc_io_index != 0 ||
      sc->sc_io_base < 0x800000 || (sc->sc_io_base & 3) ||
      (uint64_t)sc->sc_io_base+8 > sc->sc_fwsz ||
      !(w[0]&1) || (w[0]&~3U) != sc->sc_io_base || w[1] > 8 || w[2] > 8) {
    return EIO;
  }
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, sc->sc_io_base, 8, BUS_SPACE_BARRIER_READ);
  if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, sc->sc_io_base+4) != 0) {
    return EIO;
  }
 }
 for (j = 0; j < 3; j++) saved[j] = w[j];
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != saved[0] || w[1] != saved[1] || w[2] != saved[2]) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 r->completed = 1;

 return 0;
}

static int
fthd_output65(struct facetimehd_softc *sc, unsigned int recycle)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r;

 uint64_t base, entry, end;
 uint32_t tx[10] = {0}, rx[2], w[3], after[3], saved[3], value;
 unsigned int words, opcode, req, resp, i, j;

 if (recycle > 1 || !sc->sc_setfile59.completed || !sc->sc_setfile59.reserved ||
     !sc->sc_setfile59.published || sc->sc_sensor_count != 2 ||
     ch->size != 8 || ch->index != 1+recycle) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cam61[i].completed ||
     !sc->sc_cam61[i].reserved || !sc->sc_cam61[i].published) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_selectcrop63[i].completed ||
     !sc->sc_selectcrop63[i].published || !sc->sc_selectcrop63[i].reserved) return EIO;
 if (recycle && (!sc->sc_output65[0].completed || !sc->sc_output65[0].published ||
     !sc->sc_output65[0].reserved)) return EIO;
 r = &sc->sc_output65[recycle];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 r->attempted = 1;
 opcode = recycle ? 0x10e : 0xb01;
 words = recycle ? 4 : 10;
 req = resp = words*4;
 tx[1] = opcode;
 /* Wire order from isp_cmd_channel_output_config and Linux wrapper. */
 if (recycle) tx[3] = 1;
 else { tx[3]=fthd_profile(sc)->width; tx[4]=fthd_profile(sc)->height; tx[6]=1; tx[7]=(2 * fthd_profile(sc)->width); tx[8]=fthd_profile(sc)->width; tx[9]=0x7ff; }
 base = recycle ? sc->sc_output65[0].end : sc->sc_selectcrop63[1].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 if (base < sc->sc_setfile59.end || base < sc->sc_cam61[0].end ||
     base < sc->sc_cam61[1].end || sc->sc_cam61[1].end <= sc->sc_cam61[1].base ||
     base < sc->sc_selectcrop63[0].end || base < sc->sc_selectcrop63[1].end ||
     sc->sc_selectcrop63[1].end <= sc->sc_selectcrop63[1].base ||
     (recycle && sc->sc_output65[0].end <= sc->sc_output65[0].base)) return EIO;
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 /* Only reuse the retained, successfully completed PRINT/CONFIG descriptor. */
 if (!sc->sc_cmd55[recycle].reserved || entry != sc->sc_cmd55[recycle].entry ||
     sc->sc_cmd55[recycle].base < 0x800000 || (sc->sc_cmd55[recycle].base & 3) ||
     (uint64_t)sc->sc_cmd55[recycle].base+8 > sc->sc_fwsz ||
     sc->sc_cmd55[recycle].end > base ||
     !(w[0]&1) || (w[0]&~3U) != sc->sc_cmd55[recycle].base ||
     w[1] > (recycle ? 40U : 12U) || w[2] > (recycle ? 40U : 8U)) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, sc->sc_cmd55[recycle].base, 8, BUS_SPACE_BARRIER_READ);
 if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, sc->sc_cmd55[recycle].base+4) != (recycle ? 3U : 4U)) {
   return EIO;
 }

 for (j = 0; j < 3; j++) saved[j] = w[j];
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != saved[0] || w[1] != saved[1] || w[2] != saved[2]) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 r->completed = 1;

 return 0;
}

static int
fthd_batch69(struct facetimehd_softc *sc, unsigned int step)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r, *prior;

 uint64_t base, entry, end;
 uint32_t tx[4] = {0}, rx[2], w[3], after[3], saved[3], value;
 unsigned int words, opcode, req, resp, i, j;
 static const unsigned int opcodes[4] = {0x10f,0x8206,0xc00,0xc300};
 static const unsigned int sizes[4] = {16,16,12,12};
 static const unsigned int oldop[4] = {0x10d,0x111,0x106,0x106};
 static const unsigned int oldreq[4] = {166,20,104,104};
 static const unsigned int oldresp[4] = {166,8,104,104};

 if (step > 3) return EIO;

 if (!sc->sc_setfile59.completed || !sc->sc_setfile59.reserved ||
     !sc->sc_setfile59.published || sc->sc_sensor_count != 2 ||
     ch->size != 8 || ch->index != 3+step) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cam61[i].completed ||
     !sc->sc_cam61[i].reserved || !sc->sc_cam61[i].published ||
     !sc->sc_selectcrop63[i].completed || !sc->sc_selectcrop63[i].published ||
     !sc->sc_selectcrop63[i].reserved || !sc->sc_output65[i].completed ||
     !sc->sc_output65[i].reserved || !sc->sc_output65[i].published) return EIO;
 for (i = 0; i < step; i++) if (!sc->sc_batch69[i].completed ||
     !sc->sc_batch69[i].reserved || !sc->sc_batch69[i].published) return EIO;
 r = &sc->sc_batch69[step];
 prior = step == 0 ? &sc->sc_chinfo57 : step == 1 ? &sc->sc_setfile59 : &sc->sc_cam61[step-2];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 r->attempted = 1;
 opcode = opcodes[step];
 req = resp = sizes[step]; words = req/4;
 tx[1] = opcode;
 if (step == 1) tx[3] = 3;
 base = step ? sc->sc_batch69[step-1].end : sc->sc_output65[1].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 if (base < sc->sc_setfile59.end || base < sc->sc_cam61[0].end ||
     base < sc->sc_cam61[1].end || sc->sc_cam61[1].end <= sc->sc_cam61[1].base ||
     base < sc->sc_selectcrop63[0].end || base < sc->sc_selectcrop63[1].end ||
     sc->sc_selectcrop63[1].end <= sc->sc_selectcrop63[1].base ||
     base < sc->sc_output65[0].end || base < sc->sc_output65[1].end) return EIO;
 for (i = 0; i < step; i++) if (base < sc->sc_batch69[i].end ||
     sc->sc_batch69[i].end <= sc->sc_batch69[i].base) return EIO;
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 /* Only reuse the retained, successfully completed CH_INFO/SET_FILE/CAMERA_CONFIG descriptor. */
 if (!prior->reserved || !prior->completed || !prior->published || entry != prior->entry ||
     prior->base < 0x800000 || (prior->base & 3) ||
     (uint64_t)prior->base+8 > sc->sc_fwsz ||
     prior->end > base ||
     !(w[0]&1) || (w[0]&~3U) != prior->base ||
     w[1] > oldreq[step] || w[2] > oldresp[step]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, prior->base, 8, BUS_SPACE_BARRIER_READ);
 if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, prior->base+4) != oldop[step]) {
   return EIO;
 }

 for (j = 0; j < 3; j++) saved[j] = w[j];
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != saved[0] || w[1] != saved[1] || w[2] != saved[2]) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 r->completed = 1;

 return 0;
}

static int
fthd_batch73(struct facetimehd_softc *sc, unsigned int step)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r, *prior;

 uint64_t base, entry, end;
 uint32_t tx[4] = {0}, rx[2], w[3], after[3], saved[3], value;
 unsigned int words, opcode, req, resp, i, j;
 static const unsigned int opcodes[4] = {0x218,0x21a,0x229,0x115};
 static const unsigned int sizes[4] = {16,16,16,16};
 static const unsigned int oldop[4] = {0x107,0x801,0xb01,0x10e};
 static const unsigned int oldreq[4] = {16,28,40,16};
 static const unsigned int oldresp[4] = {16,28,40,16};

 if (step > 3) return EIO;

 if (!sc->sc_setfile59.completed || !sc->sc_setfile59.reserved ||
     !sc->sc_setfile59.published || sc->sc_sensor_count != 2 ||
     ch->size != 8 || ch->index != ((7+step)&7)) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cam61[i].completed ||
     !sc->sc_cam61[i].reserved || !sc->sc_cam61[i].published ||
     !sc->sc_selectcrop63[i].completed || !sc->sc_selectcrop63[i].published ||
     !sc->sc_selectcrop63[i].reserved || !sc->sc_output65[i].completed ||
     !sc->sc_output65[i].reserved || !sc->sc_output65[i].published) return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_batch69[i].completed ||
     !sc->sc_batch69[i].reserved || !sc->sc_batch69[i].published) return EIO;
 for (i = 0; i < step; i++) if (!sc->sc_batch73[i].completed ||
     !sc->sc_batch73[i].reserved || !sc->sc_batch73[i].published) return EIO;
 r = &sc->sc_batch73[step];
 prior = step < 2 ? &sc->sc_selectcrop63[step] : &sc->sc_output65[step-2];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 r->attempted = 1;
 opcode = opcodes[step];
 req = resp = sizes[step]; words = req/4;
 tx[1] = opcode;
 /* SIF bytes: param1=1,param2=1,unknown0=0,unknown1=0. */
 tx[3] = step == 0 ? 60 : step == 1 ? 75 : step == 2 ? 8 : 0x00000101;
 base = step ? sc->sc_batch73[step-1].end : sc->sc_batch69[3].end;
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > 0x1000000 ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 if (base < sc->sc_setfile59.end || base < sc->sc_cam61[0].end ||
     base < sc->sc_cam61[1].end || sc->sc_cam61[1].end <= sc->sc_cam61[1].base ||
     base < sc->sc_selectcrop63[0].end || base < sc->sc_selectcrop63[1].end ||
     sc->sc_selectcrop63[1].end <= sc->sc_selectcrop63[1].base ||
     base < sc->sc_output65[0].end || base < sc->sc_output65[1].end) return EIO;
 for (i = 0; i < step; i++) if (base < sc->sc_batch73[i].end ||
     sc->sc_batch73[i].end <= sc->sc_batch73[i].base) return EIO;
 for (i = 0; i < 4; i++) if (base < sc->sc_batch69[i].end ||
     sc->sc_batch69[i].end <= sc->sc_batch69[i].base) return EIO;
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 /* Only reuse the retained, successfully completed SELECT/CROP/OUTPUT/RECYCLE_MODE descriptor. */
 if (!prior->reserved || !prior->completed || !prior->published || entry != prior->entry ||
     prior->base < 0x800000 || (prior->base & 3) ||
     (uint64_t)prior->base+8 > sc->sc_fwsz ||
     prior->end > base ||
     !(w[0]&1) || (w[0]&~3U) != prior->base ||
     w[1] > oldreq[step] || w[2] > oldresp[step]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, prior->base, 8, BUS_SPACE_BARRIER_READ);
 if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, prior->base+4) != oldop[step]) {
   return EIO;
 }

 for (j = 0; j < 3; j++) saved[j] = w[j];
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != saved[0] || w[1] != saved[1] || w[2] != saved[2]) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 r->completed = 1;

 return 0;
}

/* Read-only diagnostic. Never consume, follow arbitrary pointers, or ACK. */
static void
fthd_diag75d(struct facetimehd_softc *sc, const char *phase)
{
 static const unsigned int ids[4] = {5,6,0,1};

 const struct fthd_channel39 *ch;
 uint64_t end, off, addr;
 uint32_t w[3];
 unsigned int k, i, j, ready, shown, bytes;
 if (!sc->sc_channels_valid || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     sc->sc_ispsz < 0x41004) return;

 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41000,4,BUS_SPACE_BARRIER_READ);
 (void)bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

 for(k=0;k<4;k++) {
  ch=&sc->sc_channels[ids[k]];
  end=(uint64_t)ch->offset+(uint64_t)ch->size*64;
  if (!ch->size || ch->size>512 || ch->index>=ch->size || (ch->offset&63) ||
      ch->offset<0x800000 || end>sc->sc_fwsz || end>(uint64_t)0x800000+sc->sc_queue_bytes) {
   continue;
  }
  ready=shown=0;
  for(i=0;i<ch->size;i++) {
   off=(uint64_t)ch->offset+(uint64_t)i*64;
   bus_space_barrier(sc->sc_fwt,sc->sc_fwh,off,12,BUS_SPACE_BARRIER_READ);
   for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,off+4*j);
   if (!(w[0]&1)) ready++;
   if(k==2 && (w[0]&1) && i!=ch->index) continue;
   if(k==2 && shown>=16) continue;
   shown++;

   /* Terminal bytes only from the retained first allocation's payload. */
   addr=w[0]&~3U;
   if(k==2 && !(w[0]&1) && w[1] && w[1]<=512 &&
       sc->sc_shm_record_count==4 && sc->sc_shm_records[0].published &&
       sc->sc_shm_records[0].reserved && sc->sc_shm_records[0].payload==0xb0c040 &&
       sc->sc_shm_records[0].end==0xb1c040 &&
       addr>=0xb0c040 && addr+(uint64_t)w[1]<=0xb1c040 &&
       addr+(uint64_t)w[1]<=sc->sc_fwsz) {
    bytes=w[1]<64?w[1]:64;
    /* DWORD reads stay entirely inside the validated payload, including tail. */
    for(j=0;j+4<=bytes;j+=4) {
     bus_space_barrier(sc->sc_fwt,sc->sc_fwh,addr+j,4,BUS_SPACE_BARRIER_READ);
     (void)bus_space_read_4(sc->sc_fwt,sc->sc_fwh,addr+j);
    }
   }
   bus_space_barrier(sc->sc_fwt,sc->sc_fwh,off,12,BUS_SPACE_BARRIER_READ);
   for(j=0;j<3;j++) (void)bus_space_read_4(sc->sc_fwt,sc->sc_fwh,off+4*j);
  }
 }
 if(sc->sc_prestart84[1].reserved && sc->sc_prestart84[1].base==0xb3f000 && sc->sc_fwsz>=0xb3f00c) {
  for(j=0;j<3;j++) {
   bus_space_barrier(sc->sc_fwt,sc->sc_fwh,0xb3f000+j*4,4,BUS_SPACE_BARRIER_READ);
   (void)bus_space_read_4(sc->sc_fwt,sc->sc_fwh,0xb3f000+j*4);
  }
 }
}

/* One exact allocation, triggered only after the original FACE_ENABLE wait. */
static int
fthd_shm75e_lat67_impl(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch=&sc->sc_channels[5];
 struct fthd_shm_record43 *r=&sc->sc_shm75e;
 struct fthd_cmd55_record *cmd=&sc->sc_prestart84[1];
 uint32_t w[3], v, tag = 0;
 unsigned int i, j;
 struct fthd_early68_guard early68={0};
 const uint32_t base=0xb40000, payload=0xb40040, end=0xd9d780;
 const uint32_t entry=0x80ac00, request=0x25d740;
 if(sc->sc_shm75e_attempted || !sc->sc_channels_valid || !sc->sc_fw_mapped ||
    !sc->sc_isp_mapped || sc->sc_ispsz<0x41024 || sc->sc_fwsz<end ||
    sc->sc_shm_record_count!=4 || ch->index!=4 || ch->size!=8 ||
    ch->offset!=0x80ab00 || ch->type!=1 || ch->source!=3 ||
    (uint64_t)ch->offset+512>(uint64_t)0x800000+sc->sc_queue_bytes ||
    !cmd->reserved || !cmd->published || cmd->completed ||
    cmd->base!=0xb3f000 || cmd->end!=0xb3f00c || cmd->entry!=0x808800 ||
    sc->sc_channels[1].index!=5) {
  return EIO;
 }
 sc->sc_shm75e_attempted=1;
 for(i=0;i<4;i++) if(!sc->sc_shm_records[i].reserved ||
     !sc->sc_shm_records[i].published || sc->sc_shm_records[i].end>base) return EIO;
 for(i=2;i<11;i++) if(sc->sc_prestart84[i].reserved || sc->sc_prestart84[i].published) return EIO;
 /* Exact request must survive two samples; no free or unknown size accepted. */
 for(i=0;i<2;i++) {
  bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_READ);
  for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry+j*4);

  if(i==0) tag=w[2];
  if(w[0]!=0 || w[1]!=request || w[2]!=tag) return EIO;
 }
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,cmd->entry,4,BUS_SPACE_BARRIER_READ);
 v=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,cmd->entry);
 if(v!=cmd->base) {return EIO;}
 r->base=base;r->payload=payload;r->end=end;r->entry=entry;r->request=request;r->tag=tag;r->reserved=1;

 if(fthd_early68_begin(sc,&early68,108,4,end-base,r,cmd))return EIO;
 for(i=base;i<end;i+=4) {
  if(early68.active && i!=base && !((i-base)%early68.quantum) &&
      fthd_early68_checkpoint(&early68,i-base)) {fthd_early68_end(&early68,EIO);return EIO;}
  bus_space_write_4(sc->sc_fwt,sc->sc_fwh,i,0);
 }
 fthd_early68_end(&early68,0);
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,base,end-base,BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 if(fthd_early68_begin(sc,&early68,109,4,end-base,r,cmd))return EIO;
 for(i=base;i<end;i+=4) {
  if(early68.active && i!=base && !((i-base)%early68.quantum) &&
      fthd_early68_checkpoint(&early68,i-base)) {fthd_early68_end(&early68,EIO);return EIO;}
  if(bus_space_read_4(sc->sc_fwt,sc->sc_fwh,i)!=0) {
  fthd_early68_end(&early68,EIO);return EIO;
  }
 }
 fthd_early68_end(&early68,0);
 r->prepared=1;

 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_READ);
 for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry+j*4);
 if(w[0]!=0 || w[1]!=request || w[2]!=tag) {
  return EIO;
 }
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,cmd->entry,4,BUS_SPACE_BARRIER_READ);
 if(bus_space_read_4(sc->sc_fwt,sc->sc_fwh,cmd->entry)!=cmd->base) {
  return EIO;
 }
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry+4,0);
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry+8,0);
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry,payload|1);
 r->published=1;ch->index=5;
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_WRITE);
 fthd_reg97_write(sc, 1, sc->sc_ispt,sc->sc_isph,0x41020,0x80);
 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41020,4,BUS_SPACE_BARRIER_WRITE);

 return 0;
}

static int
fthd_shm75e(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,107,4,0);
 int error=fthd_shm75e_lat67_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

static int
fthd_shm79f_lat67_impl(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch=&sc->sc_channels[5];
 struct fthd_shm_record43 *r=&sc->sc_shm79f;
 struct fthd_cmd55_record *cmd=&sc->sc_prestart84[5];
 uint32_t w[3], v, tag = 0;
 unsigned int i, j;
 struct fthd_early68_guard early68={0};
 const uint32_t base=0xda2000, payload=0xda2040, end=payload+FTHD_CONFIG0_SHM_BYTES;
 const uint32_t entry=0x80ac40, request=FTHD_CONFIG0_SHM_BYTES;
 if(sc->sc_shm79f_attempted || !sc->sc_channels_valid || !sc->sc_fw_mapped ||
    !sc->sc_isp_mapped || sc->sc_ispsz<0x41024 || sc->sc_fwsz<end ||
    sc->sc_shm_record_count!=4 || ch->index!=5 || ch->size!=8 ||
    ch->offset!=0x80ab00 || ch->type!=1 || ch->source!=3 ||
    (uint64_t)ch->offset+512>(uint64_t)0x800000+sc->sc_queue_bytes ||
    !cmd->reserved || !cmd->published || cmd->completed ||
    cmd->base!=0xda1000 || cmd->end!=0xda100c || cmd->entry!=0x808700 ||
    sc->sc_channels[1].index!=1) {
  return EIO;
 }
 if(!sc->sc_shm75e.reserved || !sc->sc_shm75e.prepared ||
    !sc->sc_shm75e.published || sc->sc_shm75e.base!=0xb40000 ||
    sc->sc_shm75e.end!=0xd9d780) return EIO;
 for(i=0;i<5;i++) if(!sc->sc_prestart84[i].completed ||
    !sc->sc_prestart84[i].reserved || !sc->sc_prestart84[i].published ||
    sc->sc_prestart84[i].end>base) return EIO;
 sc->sc_shm79f_attempted=1;
 for(i=0;i<4;i++) if(!sc->sc_shm_records[i].reserved ||
     !sc->sc_shm_records[i].published || sc->sc_shm_records[i].end>base) return EIO;
 for(i=6;i<11;i++) if(sc->sc_prestart84[i].reserved || sc->sc_prestart84[i].published) return EIO;
 /* Exact request must survive two samples; no free or unknown size accepted. */
 for(i=0;i<2;i++) {
  bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_READ);
  for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry+j*4);

  if(i==0) tag=w[2];
  if(w[0]!=0 || w[1]!=request || w[2]!=tag) return EIO;
 }
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,cmd->entry,4,BUS_SPACE_BARRIER_READ);
 v=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,cmd->entry);
 if(v!=cmd->base) {return EIO;}
 r->base=base;r->payload=payload;r->end=end;r->entry=entry;r->request=request;r->tag=tag;r->reserved=1;

 if(fthd_early68_begin(sc,&early68,108,5,end-base,r,cmd))return EIO;
 for(i=base;i<end;i+=4) {
  if(early68.active && i!=base && !((i-base)%early68.quantum) &&
      fthd_early68_checkpoint(&early68,i-base)) {fthd_early68_end(&early68,EIO);return EIO;}
  bus_space_write_4(sc->sc_fwt,sc->sc_fwh,i,0);
 }
 fthd_early68_end(&early68,0);
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,base,end-base,BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 if(fthd_early68_begin(sc,&early68,109,5,end-base,r,cmd))return EIO;
 for(i=base;i<end;i+=4) {
  if(early68.active && i!=base && !((i-base)%early68.quantum) &&
      fthd_early68_checkpoint(&early68,i-base)) {fthd_early68_end(&early68,EIO);return EIO;}
  if(bus_space_read_4(sc->sc_fwt,sc->sc_fwh,i)!=0) {
  fthd_early68_end(&early68,EIO);return EIO;
  }
 }
 fthd_early68_end(&early68,0);
 r->prepared=1;

 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_READ);
 for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry+j*4);
 if(w[0]!=0 || w[1]!=request || w[2]!=tag) {
  return EIO;
 }
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,cmd->entry,4,BUS_SPACE_BARRIER_READ);
 if(bus_space_read_4(sc->sc_fwt,sc->sc_fwh,cmd->entry)!=cmd->base) {
  return EIO;
 }
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry+4,0);
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry+8,0);
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry,payload|1);
 r->published=1;ch->index=6;
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_WRITE);
 fthd_reg97_write(sc, 1, sc->sc_ispt,sc->sc_isph,0x41020,0x80);
 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41020,4,BUS_SPACE_BARRIER_WRITE);

 return 0;
}

static int
fthd_shm79f(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,107,5,0);
 int error=fthd_shm79f_lat67_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

static int
fthd_shm80g_lat67_impl(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch=&sc->sc_channels[5];
 struct fthd_shm_record43 *r=&sc->sc_shm80g;
 struct fthd_cmd55_record *cmd=&sc->sc_prestart84[6];
 uint32_t w[3], v, tag = 0;
 unsigned int i, j;
 struct fthd_early68_guard early68={0};
 const uint32_t base=0xf66000, payload=0xf66040, limit=0x1128040;
 uint32_t request=0, end;
 const uint32_t entry=0x80ac80;
 if(sc->sc_shm80g_attempted || !sc->sc_channels_valid || !sc->sc_fw_mapped ||
    !sc->sc_isp_mapped || sc->sc_ispsz<0x41024 || sc->sc_fwsz<limit ||
    sc->sc_shm_record_count!=4 || ch->index!=6 || ch->size!=8 ||
    ch->offset!=0x80ab00 || ch->type!=1 || ch->source!=3 ||
    (uint64_t)ch->offset+512>(uint64_t)0x800000+sc->sc_queue_bytes ||
    !cmd->reserved || !cmd->published || cmd->completed ||
    cmd->base!=0xf65000 || cmd->end!=0xf6500c || cmd->entry!=0x808740 ||
    sc->sc_channels[1].index!=2) {
  return EIO;
 }
 if(!sc->sc_shm75e.reserved || !sc->sc_shm75e.prepared ||
    !sc->sc_shm75e.published || sc->sc_shm75e.base!=0xb40000 ||
    sc->sc_shm75e.end!=0xd9d780) return EIO;
 for(i=0;i<6;i++) if(!sc->sc_prestart84[i].completed ||
    !sc->sc_prestart84[i].reserved || !sc->sc_prestart84[i].published ||
    sc->sc_prestart84[i].end>base) return EIO;
 if(!sc->sc_shm79f.reserved || !sc->sc_shm79f.prepared ||
    !sc->sc_shm79f.published || sc->sc_shm79f.base!=0xda2000 ||
    sc->sc_shm79f.payload!=0xda2040 || sc->sc_shm79f.end!=0xda2040 + FTHD_CONFIG0_SHM_BYTES ||
    sc->sc_shm79f.request!=FTHD_CONFIG0_SHM_BYTES || limit>0x1400000) return EIO;
 sc->sc_shm80g_attempted=1;
 for(i=0;i<4;i++) if(!sc->sc_shm_records[i].reserved ||
     !sc->sc_shm_records[i].published || sc->sc_shm_records[i].end>base) return EIO;
 for(i=7;i<11;i++) if(sc->sc_prestart84[i].reserved || sc->sc_prestart84[i].published) return EIO;
 /* Exact request must survive two samples; no free or unknown size accepted. */
 for(i=0;i<2;i++) {
  bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_READ);
  for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry+j*4);

  if(i==0) {
   request=w[1];tag=w[2];
   if(request!=FTHD_CONFIG0_SHM_BYTES || request>limit-payload)return EIO;
  }
  if(w[0]!=0 || w[1]!=request || w[2]!=tag) return EIO;
 }
 end=payload+request;
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,cmd->entry,4,BUS_SPACE_BARRIER_READ);
 v=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,cmd->entry);
 if(v!=cmd->base) {return EIO;}
 r->base=base;r->payload=payload;r->end=end;r->entry=entry;r->request=request;r->tag=tag;r->reserved=1;

 if(fthd_early68_begin(sc,&early68,108,6,end-base,r,cmd))return EIO;
 for(i=base;i<end;i+=4) {
  if(early68.active && i!=base && !((i-base)%early68.quantum) &&
      fthd_early68_checkpoint(&early68,i-base)) {fthd_early68_end(&early68,EIO);return EIO;}
  bus_space_write_4(sc->sc_fwt,sc->sc_fwh,i,0);
 }
 fthd_early68_end(&early68,0);
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,base,end-base,BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 if(fthd_early68_begin(sc,&early68,109,6,end-base,r,cmd))return EIO;
 for(i=base;i<end;i+=4) {
  if(early68.active && i!=base && !((i-base)%early68.quantum) &&
      fthd_early68_checkpoint(&early68,i-base)) {fthd_early68_end(&early68,EIO);return EIO;}
  if(bus_space_read_4(sc->sc_fwt,sc->sc_fwh,i)!=0) {
  fthd_early68_end(&early68,EIO);return EIO;
  }
 }
 fthd_early68_end(&early68,0);
 r->prepared=1;

 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_READ);
 for(j=0;j<3;j++) w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry+j*4);
 if(w[0]!=0 || w[1]!=request || w[2]!=tag) {
  return EIO;
 }
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,cmd->entry,4,BUS_SPACE_BARRIER_READ);
 if(bus_space_read_4(sc->sc_fwt,sc->sc_fwh,cmd->entry)!=cmd->base) {
  return EIO;
 }
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry+4,0);
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry+8,0);
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt,sc->sc_fwh,entry,payload|1);
 r->published=1;ch->index=7;
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,12,BUS_SPACE_BARRIER_WRITE);
 fthd_reg97_write(sc, 1, sc->sc_ispt,sc->sc_isph,0x41020,0x80);
 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41020,4,BUS_SPACE_BARRIER_WRITE);

 return 0;
}

static int
fthd_shm80g(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,107,6,0);
 int error=fthd_shm80g_lat67_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

/* STAGE101: only the eleven pre-CH_START pipeline commands.
 * Keep the exact seven-block layout; never allocate a different request here.
 * Unknown requests stop without ACK. The capture-time allocator is not used.
 */
static int
fthd_service101(struct facetimehd_softc *sc, unsigned int step)
{
 static const unsigned int ids[3]={0,5,6};
 static const uint32_t offsets[3]={0x800700,0x80ab00,0x80ad00};
 static const uint32_t sizes[3]={512,8,8}, types[3]={2,1,1}, sources[3]={0,3,2};
 struct fthd_channel39 *ch;
 struct fthd_cmd55_record *cmd;
 uint32_t entry, flags;
 unsigned int k;
 int error;
 if(fthd_early68_owner==sc || fthd_cold72_owner==sc)return EBUSY;
 if(sc->sc_dev.dv_cfdata->cf_flags<100 || step>10 ||
    sc->sc_service101_active || !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
    sc->sc_fwsz<0x1400000 || sc->sc_ispsz<0x41028 ||
    sc->sc_capture88_attempted || sc->sc_start88_published ||
    sc->sc_shm_record_count!=4 || sc->sc_service88_count>=16384) goto fail;
 cmd=&sc->sc_prestart84[step];
 if(!cmd->reserved || !cmd->published || cmd->completed) goto fail;
 for(k=0;k<3;k++) {
  ch=&sc->sc_channels[ids[k]];
  if(ch->offset!=offsets[k] || ch->size!=sizes[k] || ch->type!=types[k] ||
     ch->source!=sources[k] || ch->index>=ch->size ||
     (uint64_t)ch->offset+ch->size*64U>(uint64_t)0x800000+sc->sc_queue_bytes) goto fail;
 }
 sc->sc_service101_calls++;
 sc->sc_service101_active=1;
 error=fthd_ack94(sc);
 sc->sc_service101_active=0;
 if(error) goto fail;
 ch=&sc->sc_channels[5];entry=ch->offset+ch->index*64;
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,4,BUS_SPACE_BARRIER_READ);
 flags=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry);
 if(!(flags&1)) {
  if(step==1 && ch->index==4 && !sc->sc_shm75e_attempted) error=fthd_shm75e(sc);
  else if(step==5 && ch->index==5 && !sc->sc_shm79f_attempted) error=fthd_shm79f(sc);
  else if(step==6 && ch->index==6 && !sc->sc_shm80g_attempted) error=fthd_shm80g(sc);
  else goto fail;
  if(error) goto fail;
  sc->sc_service101_shm++;
 }
 /* Reuse bounded terminal/IO_T2H handlers; skip generic SHM and frame rings. */
 sc->sc_service101_active=1;
 error=fthd_service88(sc);
 sc->sc_service101_active=0;
 if(error) goto fail;
 return 0;
fail:
 return EIO;
}

static unsigned int
fthd_capture_fps(const struct facetimehd_softc *sc)
{
 if (sc->sc_active56_front)
  sc = sc->sc_active56_front;
 return sc->sc_capture_fps == 25 ? 25 : 30;
}

/* AE lower frame-rate limit, in frames per second. */
#define FTHD_AE_MIN_FPS 5U

static int
fthd_prestart84(struct facetimehd_softc *sc, unsigned int step)
{
 struct fthd_channel39 *ch = &sc->sc_channels[1];
 struct fthd_cmd55_record *r, *prior;

 uint64_t base, entry, end;
 uint32_t tx[4] = {0}, rx[2], w[3], after[3], saved[3], value;
 unsigned int words, opcode, req, resp, i, j;
 static const unsigned int opcodes[11] = {0x124,0xd05,0xd00,0x208,0x20a,0xc100,0xc102,0xc113,0x8106,0xb02,0xb03};
 static const unsigned int sizes[11] = {0x10,0xc,0xc,0x10,0x10,0xc,0xc,0xc,0x10,0x10,0x10};
 static const unsigned int oldop[11] = {0x10f,0x8206,0xc00,0xc300,0x218,0x21a,0x229,0x115,0x124,0xd05,0xd00};
 static const unsigned int oldreq[11] = {0x10,0x10,0xc,0xc,0x10,0x10,0x10,0x10,0x10,0xc,0xc};
 static const unsigned int oldresp[11] = {0x10,0x10,0xc,0xc,0x10,0x10,0x10,0x10,0x10,0xc,0xc};
 static const unsigned int params[11] = {0x10002,0x0,0x0,0x2800,0x2800,0x0,0x0,0x0,0x0,0x80,0x80};

 if (step > 10) return EIO;

 if (!sc->sc_setfile59.completed || !sc->sc_setfile59.reserved ||
     !sc->sc_setfile59.published || sc->sc_sensor_count != 2 ||
     ch->size != 8 || ch->index != ((3+step)&7)) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cam61[i].completed ||
     !sc->sc_cam61[i].reserved || !sc->sc_cam61[i].published ||
     !sc->sc_selectcrop63[i].completed || !sc->sc_selectcrop63[i].published ||
     !sc->sc_selectcrop63[i].reserved || !sc->sc_output65[i].completed ||
     !sc->sc_output65[i].reserved || !sc->sc_output65[i].published) return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_batch69[i].completed ||
     !sc->sc_batch69[i].reserved || !sc->sc_batch69[i].published) return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_batch73[i].completed ||
     !sc->sc_batch73[i].reserved || !sc->sc_batch73[i].published) return EIO;
 for (i = 0; i < step; i++) if (!sc->sc_prestart84[i].completed ||
     !sc->sc_prestart84[i].reserved || !sc->sc_prestart84[i].published) return EIO;
 r = &sc->sc_prestart84[step];
 prior = step < 4 ? &sc->sc_batch69[step] : step < 8 ? &sc->sc_batch73[step-4] : &sc->sc_prestart84[step-8];
 if (r->attempted || !sc->sc_io_completed || !sc->sc_io_reserved ||
     !sc->sc_io_published || !sc->sc_channels_valid ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     sc->sc_ispsz < 0x41024 || ch->type != 0 || ch->source != 1 ||
     ch->size == 0 || ch->index >= ch->size || ch->offset < 0x800000 ||
     (ch->offset & 63) || (!sc->sc_chinfo57.completed || !sc->sc_cal_reserved || !sc->sc_cal_prepared ||
      !fthd_cal58_valid(sc))) {
   return EIO;
 }
 r->attempted = 1;
 opcode = opcodes[step];
 req = resp = sizes[step]; words = req/4;
 tx[1] = opcode;
 /* Error params are two u16. Linux rate is u16 in 1/256 fps units. */
 tx[3] = params[step];
 if (sc->sc_dev.dv_cfdata->cf_flags >= 89 && (step == 3 || step == 4)) {
  tx[3] = (step == 3 ? fthd_capture_fps(sc) : FTHD_AE_MIN_FPS) * 256U;
 }
 if (step >= 2 && (!sc->sc_shm75e.reserved || !sc->sc_shm75e.prepared ||
     !sc->sc_shm75e.published || sc->sc_shm75e.base != 0xb40000 ||
     sc->sc_shm75e.payload != 0xb40040 || sc->sc_shm75e.end != 0xd9d780 ||
     sc->sc_shm75e.request != 0x25d740 || sc->sc_channels[5].index != (step >= 7 ? 7 : step >= 6 ? 6 : 5))) {
  return EIO;
 }
 if (step >= 6 && (!sc->sc_shm79f.reserved || !sc->sc_shm79f.prepared ||
     !sc->sc_shm79f.published || sc->sc_shm79f.base != 0xda2000 ||
     sc->sc_shm79f.payload != 0xda2040 || sc->sc_shm79f.end != 0xda2040 + FTHD_CONFIG0_SHM_BYTES ||
     sc->sc_shm79f.request != FTHD_CONFIG0_SHM_BYTES || sc->sc_channels[5].index != (step >= 7 ? 7 : 6))) {
  return EIO;
 }
 if (step >= 7 && (!sc->sc_shm80g.reserved || !sc->sc_shm80g.prepared ||
     !sc->sc_shm80g.published || sc->sc_shm80g.base != 0xf66000 ||
     sc->sc_shm80g.payload != 0xf66040 || sc->sc_shm80g.end != 0xf66040 + sc->sc_shm80g.request ||
     sc->sc_shm80g.request != FTHD_CONFIG0_SHM_BYTES || sc->sc_channels[5].index != 7)) {
  return EIO;
 }
 base = step ? sc->sc_prestart84[step-1].end : sc->sc_batch73[3].end;
 if (step == 2) base = sc->sc_shm75e.end;
 /* The following command slots are fixed in the retained layout. */
 if (step == 6) base = 0xf65000;
 if (step == 7) base = 0x1129000;
 if (step >= 8 && base < sc->sc_shm80g.end) {
  return EIO;
 }
 if (step >= 7 && base < sc->sc_shm79f.end) {
  return EIO;
 }
 if (step >= 3 && base < sc->sc_shm75e.end) {
  return EIO;
 }
 base = (base + 4095) & ~(uint64_t)4095;
 end = base + words*4;
 entry = (uint64_t)ch->offset + (uint64_t)ch->index * 64;
 if (base < 0x800000 || end > sc->sc_fwsz || end > (step >= 7 ? 0x1400000 : 0x1000000) ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > sc->sc_fwsz ||
     (uint64_t)ch->offset + (uint64_t)ch->size*64 > (uint64_t)0x800000 + sc->sc_queue_bytes) {
   return EIO;
 }
 if (base < sc->sc_setfile59.end || base < sc->sc_cam61[0].end ||
     base < sc->sc_cam61[1].end || sc->sc_cam61[1].end <= sc->sc_cam61[1].base ||
     base < sc->sc_selectcrop63[0].end || base < sc->sc_selectcrop63[1].end ||
     sc->sc_selectcrop63[1].end <= sc->sc_selectcrop63[1].base ||
     base < sc->sc_output65[0].end || base < sc->sc_output65[1].end) return EIO;
 for (i = 0; i < step; i++) if (base < sc->sc_prestart84[i].end ||
     sc->sc_prestart84[i].end <= sc->sc_prestart84[i].base) return EIO;
 for (i = 0; i < 4; i++) if (base < sc->sc_batch69[i].end ||
     sc->sc_batch69[i].end <= sc->sc_batch69[i].base) return EIO;
 for (i = 0; i < 4; i++) if (base < sc->sc_batch73[i].end ||
     sc->sc_batch73[i].end <= sc->sc_batch73[i].base) return EIO;
 /* Cross-check all earlier reservations before touching the new block. */
 if (base < (uint64_t)sc->sc_io_base + 8 ||
     base < (uint64_t)sc->sc_args_offset + 12 ||
     base < (uint64_t)sc->sc_heap_offset + sc->sc_heap_bytes ||
     base < (uint64_t)0x800000 + sc->sc_queue_bytes || sc->sc_shm_record_count != 4)
  return EIO;
 for (i = 0; i < 4; i++) if (!sc->sc_shm_records[i].published ||
     !sc->sc_shm_records[i].reserved || base < sc->sc_shm_records[i].end) return EIO;
 for (i = 0; i < 2; i++) if (!sc->sc_cmd55[i].completed ||
     !sc->sc_cmd55[i].published || base < sc->sc_cmd55[i].end) return EIO;
 if (base < sc->sc_chinfo57.end || base < sc->sc_cal_end ||
     sc->sc_cal_base < sc->sc_chinfo57.end || sc->sc_cal_end > sc->sc_fwsz) return EIO;

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 /* Only reuse the retained, successfully completed most recent completed descriptor in this ring slot. */
 if (!prior->reserved || !prior->completed || !prior->published || entry != prior->entry ||
     prior->base < 0x800000 || (prior->base & 3) ||
     (uint64_t)prior->base+8 > sc->sc_fwsz ||
     prior->end > base ||
     !(w[0]&1) || (w[0]&~3U) != prior->base ||
     w[1] > oldreq[step] || w[2] > oldresp[step]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, prior->base, 8, BUS_SPACE_BARRIER_READ);
 if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, prior->base+4) != oldop[step]) {
   return EIO;
 }

 for (j = 0; j < 3; j++) saved[j] = w[j];
 r->base = (uint32_t)base; r->end = (uint32_t)end;
 r->entry = (uint32_t)entry; r->reserved = 1;

 for (j = 0; j < words; j++) bus_space_write_4(sc->sc_fwt, sc->sc_fwh, base+j*4, tx[j]);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, words*4, BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);
 for (j = 0; j < words; j++) {
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);
  if (value != tx[j]) {
    return EIO;
  }
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 if (step == 1) fthd_diag75d(sc, "BEFORE");
 if (step == 2) fthd_diag75d(sc, "BEFORE_FACE_START");
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (w[0] != saved[0] || w[1] != saved[1] || w[2] != saved[2]) {
   return EIO;
 }

 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+4, req);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry+8, resp);
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 bus_space_write_4(sc->sc_fwt, sc->sc_fwh, entry, r->base);
 r->published = 1;
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_WRITE);
 if (++ch->index == ch->size) ch->index = 0;
 fthd_reg97_write(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x20);
 bus_space_barrier(sc->sc_ispt, sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);

 for (i = 0; i < 2001; i++) {
  if (sc->sc_dev.dv_cfdata->cf_flags >= 100 && fthd_service101(sc, step)) return EIO;
  bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 4, BUS_SPACE_BARRIER_READ);
  value = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry);

  if ((value & ~3U) != r->base) {
    return EIO;
  }
  if (value & 1) break;
  if (i != 2000) delay(1000);
 }
 if (step == 1) fthd_diag75d(sc, i == 2001 ? "TIMEOUT" : "RETURNED");
 if (step == 2) fthd_diag75d(sc, i == 2001 ? "FACE_START_TIMEOUT" : "FACE_START_RETURNED");

 if (sc->sc_dev.dv_cfdata->cf_flags < 100 && i == 2001 && step == 1) {
  if (fthd_shm75e(sc) != 0) {
   return EIO;
  }

  for(i=0;i<2001;i++) {
   bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,4,BUS_SPACE_BARRIER_READ);
   value=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry);

   if((value&~3U)!=r->base) return EIO;
   if(value&1) break;
   if(i!=2000) delay(1000);
  }
  fthd_diag75d(sc,i==2001 ? "AFTER_SHM_TIMEOUT" : "AFTER_SHM_RETURNED");
 }
 if (sc->sc_dev.dv_cfdata->cf_flags < 100 && i == 2001 && step == 5) {
  if (fthd_shm79f(sc) != 0) {
   return EIO;
  }

  for(i=0;i<2001;i++) {
   bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,4,BUS_SPACE_BARRIER_READ);
   value=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry);

   if((value&~3U)!=r->base) return EIO;
   if(value&1) break;
   if(i!=2000) delay(1000);
  }
  fthd_diag75d(sc,i==2001 ? "AFTER_SHM6_TIMEOUT" : "AFTER_SHM6_RETURNED");
 }
 if (sc->sc_dev.dv_cfdata->cf_flags < 100 && i == 2001 && step == 6) {
  if (fthd_shm80g(sc) != 0) {
   return EIO;
  }

  for(i=0;i<2001;i++) {
   bus_space_barrier(sc->sc_fwt,sc->sc_fwh,entry,4,BUS_SPACE_BARRIER_READ);
   value=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,entry);

   if((value&~3U)!=r->base) return EIO;
   if(value&1) break;
   if(i!=2000) delay(1000);
  }
  fthd_diag75d(sc,i==2001 ? "AFTER_SHM7_TIMEOUT" : "AFTER_SHM7_RETURNED");
 }
 if (i == 2001) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) w[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 if (!(w[0] & 1) || (w[0] & ~3U) != r->base || w[1] > req || w[2] > resp) {
   return EIO;
 }
 /* Read only our bounded command buffer, never a returned arbitrary pointer. */
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) rx[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4);

 if (rx[1] != opcode) {
   return EIO;
 }

 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, entry, 12, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 3; j++) after[j] = bus_space_read_4(sc->sc_fwt, sc->sc_fwh, entry+j*4);
 for (j = 0; j < 3; j++) if (after[j] != w[j]) {
   return EIO;
 }
 bus_space_barrier(sc->sc_fwt, sc->sc_fwh, base, 8, BUS_SPACE_BARRIER_READ);
 for (j = 0; j < 2; j++) if (bus_space_read_4(sc->sc_fwt, sc->sc_fwh, base+j*4) != rx[j]) {
   return EIO;
 }
 r->completed = 1;

 return 0;
}

/* Host-only DMA allocation. STAGE85A probes then releases; STAGE86 retains
 * successful allocations and a host-side S2 plan. No address is published to S2 or ISP.
 * Therefore cleanup never depends on an unproven device-quiescence gate.
 * NOWAIT makes allocation failure explicit in the mountroot callback.
 */
#define FTHD85_BYTES 1843200
#if 1280 * 720 * 2 > FTHD85_BYTES
#error "capture frame exceeds buffer capacity"
#endif
#define FTHD85_PAGES 450
struct fthd_dma85_buf {
 bus_dma_segment_t segs[FTHD85_PAGES];
 bus_dmamap_t map;
 caddr_t kva;
 int nsegs, created, allocated, mapped, loaded;
};
struct fthd_dma85_probe {
 struct fthd_dma85_buf buf[2];
 uint32_t pages[2 * FTHD85_PAGES];
 uint32_t first_index[2], pte_offset[2], isp_address[2];
};

/* CAM26: relocate the existing 900-entry mapping, never add DMA targets.
 * Selected once before frame phase1; zero is the unchanged CAM25 layout. */
static uint32_t
fthd_cam26_pte(struct fthd_dma85_probe *p,unsigned int i)
{
 unsigned int base=p->first_index[0];
 return i>=base && i-base<900 ? p->pages[i-base] : 0;
}

/* CAM27 cache visibility experiment, only on owned retained host buffers.
 * CPUID.01H:EDX[19] is CLFSH. This A1398 profile requires64-byte lines.
 * PRE runs after seed verification/sync and before descriptor publication.
 * POST runs after DMA sync, before the first CPU data read.
 * No global WBINVD, device access, allocation, or mapping change here. */
static int
fthd_cam27_flush(struct facetimehd_softc *sc,unsigned int id,int post)
{
 uint64_t addr;unsigned int off,line;int error=EINVAL;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_cam27_mode)return 0;
 if(id>1 || (post!=0 && post!=1) || !sc->sc_cam27_selected ||
     sc->sc_cam27_mode>2 || sc->sc_cam27_error || sc->sc_cam25_armed ||
     sc->sc_cam26_base || sc->sc_worker133 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_session124 || !sc->sc_dma86 ||
     !sc->sc_dma86->buf[id].loaded || !sc->sc_dma86->buf[id].map ||
     !sc->sc_dma86->buf[id].kva)goto fail;
 line=curcpu()->ci_cflushsz;
 if(!(curcpu()->ci_feature_flags&(1U<<19)) || line!=64 ||
     line!=sc->sc_cam27_line){error=EOPNOTSUPP;goto fail;}
 addr=(uint64_t)sc->sc_dma86->buf[id].kva;
 if((addr&(line-1)) || (FTHD85_BYTES&(line-1)) ||
     (!post && sc->sc_cam27_pending[id]) ||
     (post && !sc->sc_cam27_pending[id]))goto fail;
 if(!post || sc->sc_cam27_mode==1) {
  mfence();
  for(off=0;off<FTHD85_BYTES;off+=line)clflush(addr+off);
  mfence();
  if(post)sc->sc_cam27_postlines[id]+=FTHD85_BYTES/line;
  else sc->sc_cam27_prelines[id]+=FTHD85_BYTES/line;
 }
 if(post){sc->sc_cam27_post[id]++;sc->sc_cam27_pending[id]=0;}
 else {sc->sc_cam27_pre[id]++;sc->sc_cam27_pending[id]=1;}
 return 0;
fail:
 sc->sc_cam27_error=error;return error;
}

static void
fthd_dma85_release(struct facetimehd_softc *sc, struct fthd_dma85_probe *p)
{
 unsigned int unloads = 0, unmaps = 0, frees = 0, destroys = 0;
 struct fthd_dma85_buf *b;
 int i;

 for (i = 1; i >= 0; i--) {
  b = &p->buf[i];
  if (b->loaded) {
   bus_dmamap_unload(sc->sc_dmat, b->map);
   unloads++;
  }
  if (b->mapped) {
   bus_dmamem_unmap(sc->sc_dmat, b->kva, FTHD85_BYTES);
   unmaps++;
  }
  if (b->allocated) {
   bus_dmamem_free(sc->sc_dmat, b->segs, b->nsegs);
   frees++;
  }
  if (b->created) {
   bus_dmamap_destroy(sc->sc_dmat, b->map);
   destroys++;
  }
 }

 free(p, M_DEVBUF, sizeof(*p));
}

static int
fthd_dma85_alloc(struct facetimehd_softc *sc, struct fthd_dma85_probe **result)
{
 struct fthd_dma85_probe *p;
 struct fthd_dma85_buf *b;
 bus_addr_t addr;
 bus_size_t len, total, off;
 unsigned int npage = 0, j, k;
 int error, i, s;

 if (!sc->sc_dmat || *result != NULL)
  return EINVAL;

 p = malloc(sizeof(*p), M_DEVBUF, M_NOWAIT | M_ZERO);
 if (p == NULL) {
  return ENOMEM;
 }
 for (i = 0; i < 2; i++) {
  b = &p->buf[i];

  error = bus_dmamap_create(sc->sc_dmat, FTHD85_BYTES,
      FTHD85_PAGES, FTHD85_BYTES, 0, BUS_DMA_NOWAIT, &b->map);
  if (error) goto out;
  b->created = 1;

  error = bus_dmamem_alloc(sc->sc_dmat, FTHD85_BYTES, 4096, 0,
      b->segs, FTHD85_PAGES, &b->nsegs, BUS_DMA_NOWAIT);
  if (error) goto out;
  b->allocated = 1;

  error = bus_dmamem_map(sc->sc_dmat, b->segs, b->nsegs,
      FTHD85_BYTES, &b->kva, BUS_DMA_NOWAIT);
  if (error) goto out;
  b->mapped = 1;

  error = bus_dmamap_load(sc->sc_dmat, b->map, b->kva,
      FTHD85_BYTES, NULL, BUS_DMA_NOWAIT);
  if (error) goto out;
  b->loaded = 1;

  if (b->map->dm_nsegs < 1 || b->map->dm_nsegs > FTHD85_PAGES) {
   error = EINVAL; goto out;
  }
  total = 0;
  for (s = 0; s < b->map->dm_nsegs; s++) {
   addr = b->map->dm_segs[s].ds_addr;
   len = b->map->dm_segs[s].ds_len;
   if ((addr & 4095) || !len || (len & 4095) ||
       len > FTHD85_BYTES - total ||
       (uint64_t)addr > 0xfffffffffffULL ||
       (uint64_t)(len - 1) > 0xfffffffffffULL - (uint64_t)addr) {
    error = EINVAL; goto out;
   }
   /* Check 32-bit page-number encoding, not hardware DMA capability. */
   for (off = 0; off < len; off += 4096) {
    if (npage >= 2 * FTHD85_PAGES) { error = EINVAL; goto out; }
    j = (uint32_t)((addr + off) >> 12);
    for (k = 0; k < npage; k++)
     if (p->pages[k] == j) { error = EINVAL; goto out; }
    p->pages[npage++] = j;
   }
   total += len;
  }
  if (total != FTHD85_BYTES || npage != (unsigned)(i + 1) * FTHD85_PAGES) {
   error = EINVAL; goto out;
  }
 }
 if (sc->sc_dev.dv_cfdata->cf_flags >= 85 && (npage != 900 || npage > 4096)) {

  error = EINVAL;
  goto out;
 }

 *result = p;
 return 0;
out:
 fthd_dma85_release(sc, p);
 return error;
}

static int
fthd_dma85(struct facetimehd_softc *sc)
{
 struct fthd_dma85_probe *p = NULL;
 struct fthd_dma85_buf *b;
 int error, i;

 if ((sc->sc_cam26_base!=0 && sc->sc_cam26_base!=1024 && sc->sc_cam26_base!=2048) ||
     sc->sc_dma85_attempted || sc->sc_dma86 != NULL ||
     sc->sc_dma86_ready || !sc->sc_dmat ||
     !sc->sc_prestart84[sc->sc_dev.dv_cfdata->cf_flags==103?8:10].completed ||
     sc->sc_channels[1].index != (sc->sc_dev.dv_cfdata->cf_flags==103?4:6))
  return EINVAL;
 sc->sc_dma85_attempted = 1;
 if (sc->sc_auto55_spare_dma) {
  p = sc->sc_auto55_spare_dma;
  for (i = 0; i < 2; i++) {
   b = &p->buf[i];
   if (!b->loaded || !b->mapped || !b->created || !b->allocated ||
       !b->map || !b->kva || p->first_index[i] != sc->sc_cam26_base+i*FTHD85_PAGES ||
       p->pte_offset[i] != 0x9000+p->first_index[i]*4 ||
       p->isp_address[i] != 0xc0000000U+p->first_index[i]*4096)
    return EIO;
  }
  sc->sc_dma86 = p;
  sc->sc_dma86_ready = 1;
  sc->sc_auto55_spare_dma = NULL;

  return 0;
 }
#ifdef FTHD_ACTIVE57
 if(sc->sc_active56_front && sc->sc_active56_front->sc_reuse57_dma)
  return fthd_repeat57_dma(sc);
#endif

 if (sc->sc_dma355_prepared != NULL) {
  p = sc->sc_dma355_prepared;
  sc->sc_dma355_prepared = NULL;
 } else {
  error = fthd_dma85_alloc(sc, &p);
  if (error)
   return error;
 }
 /* STAGE86 retains host resources only after the full validation above.
  * S2 PTE formula follows Linux: register 0x9000 + index*4,
  * value dma_address >> 12; ISP virtual address 0xc0000000 + index*4096.
  * This is a host-side plan. No existing S2 entry is read or overwritten.
  */
 if (sc->sc_dev.dv_cfdata->cf_flags >= 85) {
  for (i = 0; i < 2; i++) {
   p->first_index[i] = sc->sc_cam26_base + i * FTHD85_PAGES;
   p->pte_offset[i] = 0x9000 + p->first_index[i] * 4;
   p->isp_address[i] = 0xc0000000U + p->first_index[i] * 4096;
  }
  sc->sc_dma86 = p;
  sc->sc_dma86_ready = 1;

  return 0;
 }
 fthd_dma85_release(sc, p);
 return 0;
}

/* Linux clears these 4096 S2 PTEs before fthd_hw_init(). Readback here
 * is an experimental gate, not a claim that translation has been tested. */
static int
fthd_s2_clear87(struct facetimehd_softc *sc)
{
 unsigned int i;
 uint32_t v;
 if (!sc->sc_mapped || sc->sc_memsz < 0xd000 ||
     sc->sc_isp_started || sc->sc_s2_clear87_attempted)
  return EINVAL;
 sc->sc_s2_clear87_attempted = 1;

 for (i = 0; i < 4096; i++) {
  fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x9000 + i*4, 0);
 }
 bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x9000, 0x4000,
     BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);

 for (i = 0; i < 4096; i++) {
  v = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x9000 + i*4);
  if (v != 0) {
   return EIO;
  }
 }
 sc->sc_s2_clear87_done = 1;

 return 0;
}

static int
fthd_s2_map87(struct facetimehd_softc *sc)
{
 struct fthd_dma85_probe *p = sc->sc_dma86;
 struct fthd_dma85_buf *b;
 unsigned int i, j, n = 0;
 bus_size_t total, len, off;
 bus_addr_t addr;
 uint32_t v, expected;
 int s;
 if ((sc->sc_cam26_base!=0 && sc->sc_cam26_base!=1024 && sc->sc_cam26_base!=2048) ||
     sc->sc_s2_map87_attempted || !sc->sc_s2_clear87_done ||
     !sc->sc_mapped || sc->sc_memsz < 0xd000 ||
     !sc->sc_dma86_ready || p == NULL || !sc->sc_dmat ||
     !sc->sc_prestart84[sc->sc_dev.dv_cfdata->cf_flags==103?8:10].completed ||
     sc->sc_channels[1].index != (sc->sc_dev.dv_cfdata->cf_flags==103?4:6))
  return EINVAL;
 sc->sc_s2_map87_attempted = 1;
 /* Re-derive every PTE from the still-loaded maps before any publication. */
 for (i = 0; i < 2; i++) {
  b = &p->buf[i];
  if (!b->created || !b->allocated || !b->mapped || !b->loaded ||
      b->kva == NULL || b->map == NULL ||
      b->map->dm_nsegs < 1 || b->map->dm_nsegs > FTHD85_PAGES ||
      p->first_index[i] != sc->sc_cam26_base+i*450 || p->pte_offset[i] != 0x9000+sc->sc_cam26_base*4+i*1800 ||
      p->isp_address[i] != 0xc0000000U+sc->sc_cam26_base*4096+i*1843200)
   goto bad_plan;
  total = 0;
  for (s = 0; s < b->map->dm_nsegs; s++) {
   addr = b->map->dm_segs[s].ds_addr;
   len = b->map->dm_segs[s].ds_len;
   if ((addr & 4095) || !len || (len & 4095) ||
       len > FTHD85_BYTES-total || (uint64_t)addr > 0xfffffffffffULL ||
       (uint64_t)(len-1) > 0xfffffffffffULL-(uint64_t)addr)
    goto bad_plan;
   for (off = 0; off < len; off += 4096) {
    if (n >= 900 || p->pages[n] != (uint32_t)((addr+off)>>12))
     goto bad_plan;
    for (j = 0; j < n; j++)
     if (p->pages[j] == p->pages[n]) goto bad_plan;
    n++;
   }
   total += len;
  }
  if (total != FTHD85_BYTES || n != (i+1)*450) goto bad_plan;
 }

 bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x9000, 0x4000, BUS_SPACE_BARRIER_READ);
 for (i = 0; i < 4096; i++) {
  v = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x9000+i*4);
  if (v != 0) {
   return EIO;
  }
 }
 for (i = 0; i < 2; i++) {
  b = &p->buf[i];

  memset(b->kva, 0, FTHD85_BYTES);
  bus_dmamap_sync(sc->sc_dmat, b->map, 0, FTHD85_BYTES,
      BUS_DMASYNC_PREREAD | BUS_DMASYNC_PREWRITE);
 }
 sc->sc_dma87_synced = 1;
 /* From this point resources stay retained even on readback failure. */
 sc->sc_s2_map87_exposed = 1;

 for (i = 0; i < 900; i++) {
  fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x9000+(sc->sc_cam26_base+i)*4, p->pages[i]);
 }
 bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x9000, 0x4000,
     BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);

 for (i = 0; i < 4096; i++) {
  expected = fthd_cam26_pte(p,i);
  v = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x9000+i*4);
  if (v != expected) {
   return EIO;
  }
 }
 sc->sc_s2_map87_done = 1;

 return 0;
bad_plan:
 return EINVAL;
}

/* STAGE88: bounded two-buffer DMA experiment. Protocol reference:
 * patjak/facetimehd 6dc8cd85e87993ff21cb01eb333ff42afb058551.
 * No host pointer is exported. No submitted buffer is freed or requeued.
 */
#define FTHD88_DESC0 0x112d000U
#define FTHD88_CMD 0x112f000U
#define FTHD88_ARENA 0x1130000U
#define FTHD88_LIMIT 0x1400000U
#define FTHD88_COOKIE 0x88440001U
/* At least two wire cookies per session; this also bounds epoch arithmetic. */
#define FTHD131_SESSIONS ((0xffffffffU - FTHD88_COOKIE)/2U+1U)
/* One full FTHD122_TOTAL range per epoch, including the initial two buffers. */
/* Finite arithmetic guard, not the old1024-frame capture target. Tests may
 * lower this even bound to exercise graceful cutoff without millions of frames. */
#ifndef FTHD122_TOTAL
#define FTHD122_TOTAL 0x00fffffeU
#endif
typedef char fthd122_cookie_bounds[(FTHD122_TOTAL>=2U &&
    FTHD122_TOTAL<=0x00fffffeU && !(FTHD122_TOTAL&1U) &&
    FTHD88_COOKIE<=0xffffffffU-(FTHD122_TOTAL+1U))?1:-1];
/* Keep the per-stream arithmetic guard. Each completed epoch used offsets
 * 2*n+id, including n=0 for its two initial buffers. Use the larger
 * per-buffer count, not the total count (the two sides may be asymmetric).
 * An odd base preserves the existing two-buffer numbering. Never recycle a
 * cookie during the same boot, even after a validated STOP/drain.
 */
static int
fthd_cookie_next204(uint32_t base, unsigned int n0, unsigned int n1,
    uint32_t *nextp)
{
 uint64_t next;
 if(base<FTHD88_COOKIE || !(base&1U) ||
     (uint64_t)base+FTHD122_TOTAL+1ULL>0xffffffffULL ||
     n0>FTHD122_TOTAL/2U || n1>FTHD122_TOTAL/2U)return EIO;
 next=(uint64_t)base+2ULL*(n0>n1?n0:n1)+2ULL;
 if(next+FTHD122_TOTAL+1ULL>0xffffffffULL)return ENOSPC;
 *nextp=(uint32_t)next;
 return 0;
}
static uint32_t
fthd_limit125(struct facetimehd_softc *sc)
{
 return sc->sc_session124>=2?FTHD125_LIMIT:FTHD88_LIMIT;
}
static uint32_t
fthd_cookie124(struct facetimehd_softc *sc)
{
 return sc->sc_session124>=2?sc->sc_cookie_base204:FTHD88_COOKIE;
}
/* Call only with the completed native epoch still intact, under BKL. */
static int
fthd_cookie_plan204(struct facetimehd_softc *sc, uint32_t *nextp)
{
 uint32_t base=fthd_cookie124(sc),next;
 unsigned int n0=sc->sc_submit116[0],n1=sc->sc_submit116[1];
 int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_session124 || !sc->sc_stream122 || !sc->sc_stop118_drained ||
     !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
     sc->sc_done116[0]!=n0 || sc->sc_done116[1]!=n1)return EIO;
 error=fthd_cookie_next204(base,n0,n1,&next);
 if(error)return error;
 if(sc->sc_cookie116[0]!=base+2U*n0 ||
     sc->sc_cookie116[1]!=base+2U*n1+1U)return EIO;
 *nextp=next;
 return 0;
}
static uint32_t
fthd_desc124(struct facetimehd_softc *sc,unsigned int id)
{
 return sc->sc_session124>=2?sc->sc_desc124[id]:FTHD88_DESC0+id*0x1000;
}
static unsigned int
fthd_total122(struct facetimehd_softc *sc)
{
 return sc->sc_stream122?FTHD122_TOTAL:1022U;
}
static unsigned int
fthd_perbuf122(struct facetimehd_softc *sc)
{
 return sc->sc_stream122?FTHD122_TOTAL/2U:511U;
}

/* CAM33: metadata-only breadcrumbs, no new register or clock reads. Emission
 * is gated to outer warmup wait windows. Trace changes timing, not protocol.
 * mode1: outer boundaries; mode2: also existing IO wrappers. Fixed print cap.
 * Cached markers are not persistent across reset and not readable past a BKL hang.
 */
static void
fthd_cam33_mark(struct facetimehd_softc *sc,unsigned int code,unsigned int edge,
    unsigned int space,uint32_t off,uint32_t value)
{
 uint32_t *q=sc->sc_cam33_status;
 if(!q[2] || !q[4])return;
 q[6]++;q[8]=code;q[9]=edge;q[10]=off;q[11]=value;q[20]=space;
 if(code<10){q[23]=code;q[24]=edge;q[25]=q[13];}
 if(code>=10 && q[3]<2)return;
 if(q[5]>=512) {
  if(q[7]!=0xffffffffU)q[7]++;
  if(!q[19]) {
   q[19]=1;
  }
  return;
 }
 q[5]++;
}
static uint32_t
fthd_cam33_bread(struct facetimehd_softc *sc,unsigned int space,
    bus_space_tag_t t,bus_space_handle_t h,bus_size_t off)
{
 uint32_t v;fthd_cam33_mark(sc,10,1,space,(uint32_t)off,0);
 v=bus_space_read_4(t,h,off);
 fthd_cam33_mark(sc,10,2,space,(uint32_t)off,v);return v;
}
static void
fthd_cam33_bwrite(struct facetimehd_softc *sc,unsigned int space,
    bus_space_tag_t t,bus_space_handle_t h,bus_size_t off,uint32_t v)
{
 fthd_cam33_mark(sc,11,1,space,(uint32_t)off,v);
 bus_space_write_4(t,h,off,v);
 fthd_cam33_mark(sc,11,2,space,(uint32_t)off,v);
}
static void
fthd_cam33_barrier(struct facetimehd_softc *sc,unsigned int space,
    bus_space_tag_t t,bus_space_handle_t h,bus_size_t off,bus_size_t len,int flags)
{
 fthd_cam33_mark(sc,14,1,space,(uint32_t)off,(uint32_t)flags);
 bus_space_barrier(t,h,off,len,flags);
 fthd_cam33_mark(sc,14,2,space,(uint32_t)off,(uint32_t)flags);
}
static uint32_t
fthd_cam33_pread(struct facetimehd_softc *sc,int off)
{
 pcireg_t v;fthd_cam33_mark(sc,12,1,3,(uint32_t)off,0);
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,off);
 fthd_cam33_mark(sc,12,2,3,(uint32_t)off,v);return v;
}
static void
fthd_cam33_pwrite(struct facetimehd_softc *sc,int off,pcireg_t v)
{
 fthd_cam33_mark(sc,13,1,3,(uint32_t)off,v);
 pci_conf_write(sc->sc_pc,sc->sc_tag,off,v);
 fthd_cam33_mark(sc,13,2,3,(uint32_t)off,v);
}
static void
fthd_cam33_regwrite(struct facetimehd_softc *sc,unsigned int original_space,
    bus_space_tag_t t,bus_space_handle_t h,bus_size_t off,uint32_t v)
{
 fthd_cam33_mark(sc,15,1,original_space?2:1,(uint32_t)off,v);
 fthd_reg97_write(sc,original_space,t,h,off,v);
 fthd_cam33_mark(sc,15,2,original_space?2:1,(uint32_t)off,v);
}

/* LAT64: bounded BKL-owned host-only timing ring. No logging, MMIO,
 * allocation, lock change, sleeps, control writes or ownership changes in
 * begin/end. Durations include nested work and any existing sleeps; these
 * are NOT measurements of continuous kernel-lock hold time.
 * Event: sequence,begin_ns,end_ns,kind,session,pending,detail,units,error,engine.
 */
#define FTHD_LAT64_ROWS 512U
#define FTHD_LAT64_WORDS 10U
static uint64_t fthd_lat64_rows[FTHD_LAT64_ROWS][FTHD_LAT64_WORDS];
static uint64_t fthd_lat64_sequence;

static uint64_t
fthd_lat64_begin(struct facetimehd_softc *sc,unsigned int kind,
    uint32_t detail,uint64_t units)
{
 uint64_t seq,*row;
 KERNEL_ASSERT_LOCKED();
 if(fthd_lat64_sequence==UINT64_MAX)return 0;
 seq=++fthd_lat64_sequence;
 row=fthd_lat64_rows[(seq-1)%FTHD_LAT64_ROWS];
 memset(row,0,FTHD_LAT64_WORDS*sizeof(*row));
 row[0]=seq;row[1]=fthd_clock116();row[3]=kind;
 row[4]=sc?sc->sc_session124:0;row[5]=sc?sc->sc_pending131:0;
 row[6]=detail;row[7]=units;row[9]=sc && sc->sc_active56_front!=NULL;
 return seq;
}

static void
fthd_lat64_end(uint64_t seq,int error)
{
 uint64_t *row;
 KERNEL_ASSERT_LOCKED();if(!seq)return;
 row=fthd_lat64_rows[(seq-1)%FTHD_LAT64_ROWS];
 /* A long-lived outer call can be overwritten by newer nested events. */
 if(row[0]!=seq)return;
 row[8]=(uint32_t)error;row[2]=fthd_clock116();
}

/* Public video callbacks are BKL-protected. Low-level diagnostics may also
 * run outside the native worker: leave those legacy paths uninstrumented. */
static uint64_t
fthd_lat70_transition(struct facetimehd_softc *sc,unsigned int detail)
{
 if(!sc || !sc->sc_run110_registered)return 0;
 if((detail==1 || detail==2) && !sc->sc_worker133)return 0;
 return fthd_lat64_begin(sc,200,detail,0);
}

static uint64_t
fthd_lat67_stage(struct facetimehd_softc *sc,const char *expr)
{
 if(!sc || !sc->sc_run110_registered || !sc->sc_worker133 || sc->sc_session124!=1)return 0;
 return fthd_lat64_begin(sc,100,fthd_lat67_hash(expr),0);
}

static int
fthd_lat64_status(void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 const size_t bytes=(8U+FTHD_LAT64_ROWS*FTHD_LAT64_WORDS)*sizeof(uint64_t);
 uint64_t *snap;int error;
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 if(!oldp){*oldlenp=bytes;return 0;}
 if(*oldlenp<bytes){*oldlenp=bytes;return ENOMEM;}
 snap=malloc(bytes,M_DEVBUF,M_NOWAIT|M_ZERO);if(!snap)return ENOMEM;
 snap[0]=0x4c41543634ULL;snap[1]=1;snap[2]=FTHD_LAT64_ROWS;
 snap[3]=FTHD_LAT64_WORDS;snap[4]=fthd_lat64_sequence;
 snap[5]=fthd_lat64_sequence<FTHD_LAT64_ROWS?fthd_lat64_sequence:FTHD_LAT64_ROWS;
 snap[6]=fthd_clock116();
 memcpy(snap+8,fthd_lat64_rows,sizeof(fthd_lat64_rows));
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,bytes);
 free(snap,M_DEVBUF,bytes);return error;
}

static uint32_t
fthd_read88(struct facetimehd_softc *sc, uint32_t off)
{
 fthd_cam33_barrier(sc,1,sc->sc_fwt,sc->sc_fwh, off, 4, BUS_SPACE_BARRIER_READ);
 return fthd_cam33_bread(sc,1,sc->sc_fwt,sc->sc_fwh, off);
}

static void
fthd_write88(struct facetimehd_softc *sc, uint32_t off, uint32_t val)
{
 fthd_cam33_bwrite(sc,1,sc->sc_fwt,sc->sc_fwh, off, val);
 fthd_cam33_barrier(sc,1,sc->sc_fwt,sc->sc_fwh, off, 4, BUS_SPACE_BARRIER_WRITE);
}

static void
fthd_door88(struct facetimehd_softc *sc, unsigned int source)
{
 fthd_cam33_regwrite(sc, 1, sc->sc_ispt, sc->sc_isph, 0x41020, 0x10U << source);
 fthd_cam33_barrier(sc,2,sc->sc_ispt,sc->sc_isph, 0x41020, 4, BUS_SPACE_BARRIER_WRITE);
}

/* Payload reads are confined to published, retained camera-DDR allocations. */
static int
fthd_range88(struct facetimehd_softc *sc, uint32_t off, uint32_t bytes)
{
 struct fthd_shm_record43 *r;
 unsigned int i;
 uint64_t end = (uint64_t)off + bytes;
 if (!bytes || end > sc->sc_fwsz || end > fthd_limit125(sc)) return 0;
 for (i = 0; i < 7 + sc->sc_shm88_count; i++) {
  r = i < 4 ? &sc->sc_shm_records[i] : i == 4 ? &sc->sc_shm75e :
      i == 5 ? &sc->sc_shm79f : i == 6 ? &sc->sc_shm80g : &sc->sc_shm88[i-7];
  if (r->published && off >= r->payload && end <= r->end) return 1;
 }
 for (i = 0; i < 2; i++) if (sc->sc_buf88_published[i] &&
     off >= fthd_desc124(sc,i) && end <= (uint64_t)fthd_desc124(sc,i)+0x180) return 1;
 return 0;
}

static int
fthd_same88(struct facetimehd_softc *sc, uint32_t entry, const uint32_t *w)
{
 unsigned int j;
 for (j = 0; j < 3; j++) if (fthd_read88(sc,entry+j*4) != w[j]) return 0;
 return 1;
}

static void
fthd_reply88(struct facetimehd_softc *sc, struct fthd_channel39 *ch,
    uint32_t entry, uint32_t address, uint32_t response)
{
 fthd_write88(sc,entry+4,0);
 fthd_write88(sc,entry+8,response);
 fthd_write88(sc,entry,address|1U);
 ch->index = (ch->index+1) % ch->size;
 fthd_door88(sc,ch->source);
}

/* Return list copied twice before acting; bounded count and unique cookies.
 * Descriptor ownership is the firmware completion contract, not H2T ACK.
 */
/* Pure host-memory analysis; no hardware access or allocation. */
static void
fthd_cam18_profile(const uint8_t *data,unsigned int bytes,uint8_t seed,uint32_t out[8])
{
 unsigned int j,changed=0,zero=0,pages=0,page_changed=0;
 uint32_t first=0xffffffffU,last=0xffffffffU,hash=2166136261U;
 for(j=0;j<bytes;j++) {
  if(data[j]!=seed){changed++;page_changed=1;if(first==0xffffffffU)first=j;last=j;}
  if(!data[j])zero++;
  hash=(hash^data[j])*16777619U;
  if((j&4095U)==4095U || j==bytes-1){pages+=page_changed;page_changed=0;}
 }
 out[0]=changed;out[1]=bytes-changed;out[2]=zero;out[3]=pages;
 out[4]=(bytes+4095U)/4096U-pages;out[5]=first;out[6]=last;out[7]=hash;
}

/* CAM24: append-only host cache of data already read by the protocol.
 * No device read/write, clock read, allocation or printf here. BKL held.
 * Record payload is at most512 bytes. Full cache drops NEW events only.
 */
static void
fthd_cam24_event(struct facetimehd_softc *sc,unsigned int kind,uint32_t entry,
    const uint32_t *w,uint32_t off,const void *data,unsigned int bytes)
{
 uint32_t *m=sc->sc_cam24_meta,*r;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_cam20_selected || !sc->sc_cam20_mode || sc->sc_dev.dv_cfdata->cf_flags!=103)return;
 m[0]=0x43413234U;m[1]=1;m[4]=128;m[5]=144;m[6]=sc->sc_cam20_mode;
 if(m[2]>=128 || !w || kind<1 || kind>3 || bytes>512 || (bytes && !data) ||
     (kind==1 && !bytes) || (kind==2 && bytes) || (kind==3 && bytes!=168)) {
  if(m[3]!=0xffffffffU)m[3]++;return;
 }
 i=m[2];r=sc->sc_cam24_events[i];memset(r,0,sizeof(sc->sc_cam24_events[i]));
 r[0]=0x43413234U;r[1]=1;r[2]=i;r[3]=kind;r[4]=sc->sc_cam17_phase;
 r[5]=sc->sc_cam17_step;r[6]=sc->sc_cam19_count;r[7]=entry;r[8]=off;
 r[9]=w[0];r[10]=w[1];r[11]=w[2];r[12]=bytes;r[14]=sc->sc_cam20_mode;
 if(bytes)memcpy(&r[16],data,bytes);
 m[2]=i+1;
}
static int
fthd_cam24_status(struct facetimehd_softc *sc,int index,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *m=sc->sc_cam24_meta;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;if(newp || newlen)return EPERM;
 if(index<0) {
  m[0]=0x43413234U;m[1]=1;m[4]=128;m[5]=144;m[6]=sc->sc_cam20_mode;
  return sysctl_rdstruct(oldp,oldlenp,NULL,m,sizeof(sc->sc_cam24_meta));
 }
 if((unsigned int)index>=m[2] || index>=128)return ENOENT;
 return sysctl_rdstruct(oldp,oldlenp,NULL,sc->sc_cam24_events[index],sizeof(sc->sc_cam24_events[index]));
}

/* CAM25: experimental local-DDR output. The address is NOT a host DMA VA.
 * Layout is a driver allocation boundary hypothesis; cold image validation
 * is mandatory before interpreting a post-S3 result.
 */
#define FTHD25_BEGIN 0x1400000U
#define FTHD25_END 0x1800000U
static uint32_t
fthd_cam25_address(struct facetimehd_softc *sc,unsigned int id)
{
 if(sc->sc_cam34_status[3] && sc->sc_cam25_armed && id!=sc->sc_cam34_status[7])return sc->sc_dma86->isp_address[id];
 return sc->sc_cam25_armed?FTHD25_BEGIN+0x1000U+id*0x200000U:sc->sc_dma86->isp_address[id];
}
static uint32_t
fthd_cam25_seedword(uint32_t off)
{
 if(off>=0x1401000U && off<0x1401000U+FTHD85_BYTES)return 0xa5a5a5a5U;
 if(off>=0x1601000U && off<0x1601000U+FTHD85_BYTES)return 0x5a5a5a5aU;
 return 0x7d7d7d7dU;
}
/* Pure host-side range validation, including ALL known allocations. */
static int
fthd_cam25_layout(struct facetimehd_softc *sc)
{
 unsigned int i;const struct fthd_shm_record43 *r;
 if(sc->sc_dev.dv_cfdata->cf_flags!=103 || sc->sc_session124 ||
     !sc->sc_fw_mapped || sc->sc_fwsz<0x2000000U || !sc->sc_channels_valid ||
     sc->sc_num_channels!=7 || sc->sc_shm_record_count!=4 || sc->sc_shm88_count>8 ||
     fthd_limit125(sc)!=FTHD25_BEGIN || sc->sc_shm88_next>FTHD25_BEGIN ||
     sc->sc_heap_offset>=FTHD25_BEGIN || !sc->sc_heap_bytes ||
     (uint64_t)sc->sc_heap_offset+sc->sc_heap_bytes>FTHD25_BEGIN ||
     (uint64_t)sc->sc_args_offset+12>FTHD25_BEGIN ||
     (uint64_t)0x800000+sc->sc_queue_bytes>FTHD25_BEGIN ||
     (uint64_t)sc->sc_table_offset+7*80>FTHD25_BEGIN ||
     FTHD88_CMD+0x1000U>FTHD25_BEGIN)return EINVAL;
 for(i=0;i<7+sc->sc_shm88_count;i++) {
  r=i<4?&sc->sc_shm_records[i]:i==4?&sc->sc_shm75e:i==5?&sc->sc_shm79f:i==6?&sc->sc_shm80g:&sc->sc_shm88[i-7];
  if(r->reserved && (r->base>=r->end || r->end>FTHD25_BEGIN))return EINVAL;
 }
 for(i=0;i<7;i++)if((uint64_t)sc->sc_channels[i].offset+(uint64_t)sc->sc_channels[i].size*64>FTHD25_BEGIN)return EINVAL;
 return 0;
}

static int
fthd_return88(struct facetimehd_softc *sc, uint32_t entry, uint32_t *w,
    uint64_t first_ns)
{
 uint32_t list[42], off=w[0]&~3U, count, seen=0, id, k, j, n, hash;
 uint32_t cookie=fthd_cookie124(sc)+(sc->sc_requeue108_active?2U*sc->sc_series109_round:0U);
 const uint8_t *data;
 if ((off&3) || !fthd_range88(sc,off,168)) return EIO;
 for (j=0;j<42;j++) list[j]=fthd_read88(sc,off+j*4);
 count=list[1];

 if (!count || count>2) return EIO;
 for (k=0;k<count;k++) {
  j=2+k*10;
  if(sc->sc_single116) {
   if(list[j+9])return EIO;
   if(list[j+8]==sc->sc_cookie116[0])id=0;
   else if(list[j+8]==sc->sc_cookie116[1])id=1;
   else return EIO;
   if(sc->sc_done116[id]>=sc->sc_submit116[id] || sc->sc_submit116[id]>fthd_perbuf122(sc))return EIO;
  } else {
   if (list[j+8]<cookie || list[j+8]>cookie+1 || list[j+9]) return EIO;
   id=list[j+8]-cookie;
  }
  if(sc->sc_requeue108_active && !sc->sc_requeue108_published[id]) return EIO;
  if ((seen&(1U<<id)) || !sc->sc_buf88_published[id] || sc->sc_buf88_returned[id] ||
      list[j]!=fthd_cam25_address(sc,id) || list[j+1] || list[j+2] ||
      list[j+6]!=1 || list[j+7]!=2) return EIO;

  seen |= 1U<<id;
 }
 for (j=0;j<42;j++) if (fthd_read88(sc,off+j*4)!=list[j]) return EIO;
 if (!fthd_same88(sc,entry,w)) return EIO;
 fthd_cam24_event(sc,3,entry,w,off,list,sizeof(list));
 if(sc->sc_stream152_started) {
  sc->sc_dma173_us=0;
  if(fthd_stamp162(&sc->sc_dma173_us))sc->sc_dma173_us=0;
  sc->sc_dma173_count=count;sc->sc_first174_ns=first_ns;
 }
 for (id=0;id<2;id++) if (seen&(1U<<id)) {
  fthd_cam33_mark(sc,16,1,4,id,0);
  bus_dmamap_sync(sc->sc_dmat,sc->sc_dma86->buf[id].map,0,FTHD85_BYTES,
      BUS_DMASYNC_POSTREAD|BUS_DMASYNC_POSTWRITE);
  fthd_cam33_mark(sc,16,2,4,id,0);
  if(fthd_cam27_flush(sc,id,1))return EIO;
  sc->sc_buf88_returned[id]=1;
  if(sc->sc_requeue108_active) sc->sc_requeue108_returned++;
  if(sc->sc_single116)sc->sc_done116[id]++;
  if(sc->sc_stream152_started) {
   sc->sc_submit174_ns=sc->sc_pending122_ns[id];
   sc->sc_buffer174=id;
   sc->sc_cookie174=sc->sc_single116?sc->sc_cookie116[id]:cookie+id;
  }
  sc->sc_pending122_ns[id]=0;
  fthd_cam33_mark(sc,17,1,4,id,0);
  data=(const uint8_t *)sc->sc_dma86->buf[id].kva;
  hash=2166136261U; n=0;
  for (j=0;j<FTHD85_BYTES;j++) { if (data[j]) n++; hash=(hash^data[j])*16777619U; }

  sc->sc_buf88_nonzero[id]=n;
  if(sc->sc_cam18_seed_done) {
   fthd_cam18_profile(data,FTHD85_BYTES,sc->sc_cam19_active?sc->sc_cam19_seed[id]:(id?0x5aU:0xa5U),sc->sc_cam18_profile[id]);
  }
  if(sc->sc_cam19_active) {
   uint32_t *h;
   if(sc->sc_cam19_count>=10)return EIO;
   h=sc->sc_cam19_history[sc->sc_cam19_count++];
   h[0]=id;h[1]=sc->sc_single116?sc->sc_cookie116[id]:cookie+id;
   h[2]=sc->sc_single116?sc->sc_submit116[id]:0;h[3]=sc->sc_cam19_seed[id];
   h[4]=sc->sc_cam18_profile[id][0];h[5]=sc->sc_cam18_profile[id][1];
   h[6]=sc->sc_cam18_profile[id][2];h[7]=sc->sc_cam18_profile[id][3];h[8]=sc->sc_cam18_profile[id][7];
  }
  if(sc->sc_live111) {
   KERNEL_ASSERT_LOCKED();
   /* POST sync completed; no sleep/allocation before the full host copy. */
   memcpy(sc->sc_live111->pixels,data,fthd_frame_bytes(sc));
   sc->sc_live111->hdr[6]=id;
   sc->sc_live111->hdr[1]++;
   fthd_push112(sc);
  }
  fthd_cam33_mark(sc,17,2,4,id,sc->sc_cam18_profile[id][0]);
  fthd_cam33_mark(sc,18,1,0,id,0);
  sc->sc_ready116[id]=fthd_clock116();
  fthd_cam33_mark(sc,18,2,0,id,(uint32_t)sc->sc_ready116[id]);
 }
 if(sc->sc_requeue108_active && sc->sc_channels[4].index==63) sc->sc_series109_t2h_wraps++;
 fthd_reply88(sc,&sc->sc_channels[4],entry,(w[2]&0x10000000)?w[0]:0,0x80000000);
 return 0;
}

/* Poll one bounded batch. No IRQ enable/clear is required to read the rings.
 * Unknown frees fail closed. Known frees are acknowledged but storage is
 * quarantined for this boot; allocations are monotonic and never reused.
 */
/* STAGE94: acknowledge the observed snapshot before polling all rings.
 * Same pending criterion/value as Linux worker; no IRQ enable/PCI config write.
 */
/* STAGE95: bounded conventional PCI capability walk, read-only. */
static void
fthd_pci95(struct facetimehd_softc *sc,const char *phase)
{
 uint32_t status,v,ptr,seen[2]={0,0};unsigned int i,slot;
 (void)pci_conf_read(sc->sc_pc, sc->sc_tag, 0x90);
 (void)pci_conf_read(sc->sc_pc, sc->sc_tag, 0x94);
 status=pci_conf_read(sc->sc_pc,sc->sc_tag,0x04);

 if(status==0xffffffffU || !(status&0x00100000)) return;
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,0x34);
 if(v==0xffffffffU) return;
 ptr=v&255;
 for(i=0;ptr && i<48;i++) {
  if(ptr<0x40 || ptr>0xfc || (ptr&3)) break;
  slot=ptr/4;
  if(seen[slot/32]&(1U<<(slot%32))) break;
  seen[slot/32]|=1U<<(slot%32);
  v=pci_conf_read(sc->sc_pc,sc->sc_tag,ptr);

  if(v==0xffffffffU) break;
  ptr=(v>>8)&255;
 }
}

/* STAGE135 primitives reused by STAGE136 repeated idle waits. The dedicated
 * IPL_BIO mutex protects event state/saved routing; msleep drops it safely.
 * Handler masks Command.INTx before wakeup; no ring/DDR/ACK/94 writes here. */
static void
fthd_mask135_locked(struct facetimehd_softc *sc)
{
 pcireg_t cmd=pci_conf_read(sc->sc_probe135_pc,sc->sc_probe135_tag,4);
 sc->sc_probe135_armed=0;
 if(cmd!=0xffffffffU) {
  pci_conf_write(sc->sc_probe135_pc,sc->sc_probe135_tag,4,
      (cmd&0xffff)|PCI_COMMAND_INTERRUPT_DISABLE);
  cmd=pci_conf_read(sc->sc_probe135_pc,sc->sc_probe135_tag,4);
  if(cmd!=0xffffffffU && (cmd&PCI_COMMAND_INTERRUPT_DISABLE) && (cmd&6)==6)return;
 }
 /* If the PCI fence cannot be confirmed, stop our source as well. No retry
  * or resource release follows; normal worker error cleanup still runs. */
 bus_space_write_4(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41004,0);
 bus_space_barrier(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41004,4,
     BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 (void)bus_space_read_4(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41004);
 sc->sc_probe135_error=EIO;
}

static int
fthd_intr134(void *arg)
{
 struct facetimehd_softc *sc=arg;pcireg_t cmd;uint32_t pending;int claimed=0,notify=0,repeat=0;
#ifdef FTHD_ACTIVE56
 sc=fthd_active56_irq(sc);
#endif

 mtx_enter(&sc->sc_probe135_mtx);
 if(!sc->sc_probe135_armed)goto out;
 cmd=pci_conf_read(sc->sc_probe135_pc,sc->sc_probe135_tag,4);
 if(cmd==0xffffffffU || (cmd&6)!=6 || (cmd&PCI_COMMAND_INTERRUPT_DISABLE)) {
  sc->sc_probe135_error=EIO;fthd_mask135_locked(sc);notify=1;goto out;
 }
 if(!(cmd&0x00080000U))goto out; /* Shared line, camera INTx not asserted. */
 bus_space_barrier(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41000,4,BUS_SPACE_BARRIER_READ);
 pending=bus_space_read_4(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41000);
 sc->sc_probe135_pending=pending;sc->sc_probe135_cmd=cmd;
 if(pending!=0xffffffffU && (pending&0xf0))sc->sc_probe135_delivered=1;
 else {sc->sc_probe135_bad=1;sc->sc_probe135_error=EIO;}
 fthd_mask135_locked(sc);claimed=1;notify=1;
 out:
 if(notify && sc->sc_irq136_active) {
  repeat=1;
  if(sc->sc_probe135_delivered)sc->sc_irq174_ns=fthd_clock116();
  if(sc->sc_irq136_seq==0xffffffffU)sc->sc_probe135_error=EIO;
  else sc->sc_irq136_seq++;
  if(sc->sc_probe135_delivered){fthd_count133a(&sc->sc_irq136_irqs);sc->sc_irq136_seen|=sc->sc_probe135_pending&0xf0;}
  if(sc->sc_probe135_delivered)sc->sc_wake176_prepare=fthd_clock116();
 }
 mtx_leave(&sc->sc_probe135_mtx);
 if(notify){if(repeat)wakeup(&sc->sc_irq136_seq);else wakeup(&sc->sc_pauses133); }
 return claimed;
}

static int
fthd_arm135(struct facetimehd_softc *sc)
{
 pcireg_t cmd;int result=0;
 mtx_enter(&sc->sc_probe135_mtx);
 if(sc->sc_probe135_tried)goto out;
 if(!sc->sc_ih134 || !sc->sc_worker133 || !sc->sc_video120_active ||
     !sc->sc_stream122 || sc->sc_run110_state!=3 || sc->sc_pending131 ||
     !sc->sc_requeue108_active || !sc->sc_irq102_on || sc->sc_irq102_masked ||
     !sc->sc_isp_mapped || !sc->sc_isp_started || sc->sc_ispsz<0x41028 ||
     !fthd_irq102_fenced(sc,&cmd) || (cmd&6)!=6){result=-1;goto out;}
 sc->sc_probe135_pc=sc->sc_pc;sc->sc_probe135_tag=sc->sc_tag;
 sc->sc_probe135_ispt=sc->sc_ispt;sc->sc_probe135_isph=sc->sc_isph;
 sc->sc_probe135_tried=1;sc->sc_probe135_armed=1;sc->sc_probe135_start=fthd_clock116();
 pci_conf_write(sc->sc_probe135_pc,sc->sc_probe135_tag,4,
     (cmd&0xffff)&~PCI_COMMAND_INTERRUPT_DISABLE);
 cmd=pci_conf_read(sc->sc_probe135_pc,sc->sc_probe135_tag,4);
 if(cmd==0xffffffffU || (cmd&PCI_COMMAND_INTERRUPT_DISABLE) || (cmd&6)!=6) {
  sc->sc_probe135_error=EIO;fthd_mask135_locked(sc);
  sc->sc_probe135_closed=1;result=-1;goto out;
 }
 result=1;
 out:
 mtx_leave(&sc->sc_probe135_mtx);return result;
}

/* STAGE136: mask/arm/event-check/msleep under one event protocol. The
 * sleep queue is entered before msleep drops the mutex; IRQ increments seq
 * before notifying. No channel index, payload or DMA ownership changes here. */
static int
fthd_irqwait136(struct facetimehd_softc *sc)
{
 unsigned int base,i,kind=0;uint32_t pending,ready_status=0;
 uint64_t start=0,now,deadline,sleep_begin=0,sleep_end=0;
 unsigned int sleep_count=0;
 uint64_t trace179[FTHD181_SLEEP_WORDS]={0};
 int result=0,error=EIO,complete=0,slept=0;
 KERNEL_ASSERT_LOCKED();
 mtx_enter(&sc->sc_probe135_mtx);
 if(sc->sc_irq136_active || sc->sc_probe135_armed || sc->sc_irq136_error ||
     sc->sc_probe135_error || sc->sc_irq136_seq==0xffffffffU) {
  sc->sc_irq136_error=EIO;mtx_leave(&sc->sc_probe135_mtx);return EIO;
 }
 sc->sc_irq136_active=1;fthd_count133a(&sc->sc_irq136_windows);
 base=sc->sc_irq136_seq;sc->sc_irq174_ns=sc->sc_wake176_prepare=0;
 sc->sc_probe135_tried=sc->sc_probe135_closed=sc->sc_probe135_delivered=0;
 sc->sc_probe135_timeout=sc->sc_probe135_early=sc->sc_probe135_bad=0;
 sc->sc_probe135_pending=sc->sc_probe135_cmd=0;
 mtx_leave(&sc->sc_probe135_mtx);
 if(fthd_arm135(sc)!=1){mtx_enter(&sc->sc_probe135_mtx);goto locked_out;}
 mtx_enter(&sc->sc_probe135_mtx);
 start=fthd_clock116();
 if(start>~0ULL-20000000ULL)goto locked_out;
 deadline=start+20000000ULL;
 for(i=0;i<16;i++) {
  if(sc->sc_probe135_error)goto locked_out;
  if(sc->sc_irq136_seq!=base) {
   if(!slept)fthd_count133a(&sc->sc_irq136_preirq);
   kind=1;complete=1;break;
  }
  bus_space_barrier(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41000,4,BUS_SPACE_BARRIER_READ);
  pending=bus_space_read_4(sc->sc_probe135_ispt,sc->sc_probe135_isph,0x41000);
  if(pending==0xffffffffU)goto locked_out;
  if(pending&0xf0) {fthd_count133a(&sc->sc_irq136_ready);kind=2;ready_status=pending;complete=1;break;}
  now=fthd_clock116();
  if(now>=deadline) {fthd_count133a(&sc->sc_irq136_timeouts);kind=3;complete=1;break;}
  fthd_count133a(&sc->sc_irq136_sleeps);slept=1;
  if(sc->sc_stream152_started){sleep_begin=fthd_clock116();sleep_count++;}
#ifdef FTHD_SCHED180
  if(sleep_begin)
   result=fthd_msleep179(&sc->sc_irq136_seq,&sc->sc_probe135_mtx,PWAIT,
       "fthd136",deadline-now,trace179);
  else
#endif
  result=msleep_nsec(&sc->sc_irq136_seq,&sc->sc_probe135_mtx,PWAIT,"fthd136",deadline-now);
  if(sleep_begin)sleep_end=fthd_clock116();
  KERNEL_ASSERT_LOCKED(); /* msleep has also reacquired our mutex. */
  if(result!=0 && result!=EWOULDBLOCK)goto locked_out;
  if(sc->sc_irq136_seq==base && !sc->sc_probe135_error &&
      (result==0 || fthd_clock116()<deadline))fthd_count133a(&sc->sc_irq136_early);
 }
 /* A final observation covers event/timeout on the last allowed wake. */
 if(!complete && !sc->sc_probe135_error) {
  if(sc->sc_irq136_seq!=base){kind=1;complete=1;}
  else if(fthd_clock116()>=deadline){fthd_count133a(&sc->sc_irq136_timeouts);kind=3;complete=1;}
 }
 if(complete && !sc->sc_probe135_error)error=0;
 locked_out:
 /* Keep the mutex through classification AND masking: an IRQ arriving
  * here must not be counted again after a ready/timeout decision. */
 if(sc->sc_probe135_tried && !sc->sc_probe135_closed) {
  fthd_mask135_locked(sc);sc->sc_probe135_closed=1;
 }
 if(sc->sc_probe135_error)error=EIO;
 if(error)sc->sc_irq136_error=EIO;
 if(sc->sc_stream152_started && !error) {
  memcpy(sc->sc_wait179,trace179,sizeof(trace179));
  sc->sc_wait176_prepare=kind==1?sc->sc_wake176_prepare:0;
  sc->sc_wait176_sleep=sleep_begin;sc->sc_wait176_resume=sleep_end;
  sc->sc_wait176_sleeps=sleep_count;sc->sc_wait176_rc=(unsigned int)result;
  sc->sc_wait174_start=start;
  sc->sc_wait174_end=fthd_clock116();
  sc->sc_wait174_irq=kind==1?sc->sc_irq174_ns:0;
  sc->sc_wait174_kind=kind;
  sc->sc_wait174_pending=kind==1?sc->sc_probe135_pending:ready_status;
 }
 sc->sc_irq136_active=0;
 mtx_leave(&sc->sc_probe135_mtx);
 return error;
}

static int
fthd_route134(struct facetimehd_softc *sc,struct pci_attach_args *pa)
{
 pci_intr_handle_t ih;pcireg_t cmd;
 if(sc->sc_attempt134 || sc->sc_ih134 || !sc->sc_fw_mapped ||
     !sc->sc_isp_mapped || sc->sc_isp_started || sc->sc_fw_pending ||
     pa->pa_pc!=sc->sc_pc || pa->pa_tag!=sc->sc_tag)return EIO;
 sc->sc_attempt134=1;mtx_init(&sc->sc_probe135_mtx,IPL_BIO);
 cmd=pci_conf_read(sc->sc_pc,sc->sc_tag,4);
 if(cmd==0xffffffffU || (cmd&6)!=6)return EIO;
 /* Write only Command, never echo W1C Status bits. Do not enable MSI. */
 pci_conf_write(sc->sc_pc,sc->sc_tag,4,(cmd&0xffff)|PCI_COMMAND_INTERRUPT_DISABLE);
 if(!fthd_irq102_fenced(sc,&cmd) || (cmd&6)!=6)return EIO;
 if(pci_intr_map(pa,&ih)) {
  return EIO;
 }
 (void)pci_intr_string(sc->sc_pc,ih);
 sc->sc_ih134=pci_intr_establish(sc->sc_pc,ih,IPL_BIO,
     fthd_intr134,sc,sc->sc_dev.dv_xname);
 if(!sc->sc_ih134) {
  printf("%s: could not establish PCI interrupt\n", sc->sc_dev.dv_xname);return EIO;
 }
 if(!fthd_irq102_fenced(sc,&cmd) || (cmd&6)!=6) {
  pci_intr_disestablish(sc->sc_pc,sc->sc_ih134);sc->sc_ih134=NULL;return EIO;
 }

 return 0;
}

/* STAGE102: Linux fthd_irq_enable/fthd_irq_work register protocol only.
 * CPU delivery is fenced first: MSI enable must read clear and PCI
 * INTx Disable must read back set. No handler is established.
 * Status bit 3 (INTx pending) is observed, never relied on.
 */
#define FTHD102_INTX_STATUS 0x00080000U
/* Fixed, previously observed capability chain; rejects missing MSI or MSI-X
 * insertion instead of interpreting a failed capability search as MSI off. */
static int
fthd_irq102_fenced(struct facetimehd_softc *sc, pcireg_t *cmdp)
{
 static const unsigned int off[4]={0x48,0x58,0x68,0xac};
 static const unsigned int header[4]={0x5801,0x6805,0xac09,0x0010};
 pcireg_t cmd,v; unsigned int i;
 cmd=fthd_cam33_pread(sc,4);
 if(cmdp) *cmdp=cmd;
 if(cmd==0xffffffffU || !(cmd&PCI_COMMAND_INTERRUPT_DISABLE)) return 0;
 v=fthd_cam33_pread(sc,0x34);
 if(v==0xffffffffU || (v&255)!=0x48) return 0;
 for(i=0;i<4;i++) {
  v=fthd_cam33_pread(sc,off[i]);
  if(v==0xffffffffU || (v&0xffff)!=header[i] ||
      (i==1 && (v&PCI_MSI_MC_MSIE))) return 0;
 }
 return 1;
}

static int
fthd_irq102_disable_lat70_impl(struct facetimehd_softc *sc, const char *why)
{
 pcireg_t cmd=0,v94; uint32_t en; int fenced;
 if(!sc->sc_irq102_touched) return 0;
 if(sc->sc_irq102_disable_attempted) return sc->sc_irq102_disable_ok?0:EIO;
 sc->sc_irq102_disable_attempted=1;
 fthd_reg97_write(sc,1,sc->sc_ispt,sc->sc_isph,0x41004,0);
 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41004,4,BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 en=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 pci_conf_write(sc->sc_pc,sc->sc_tag,0x94,0);
 v94=pci_conf_read(sc->sc_pc,sc->sc_tag,0x94);
 fenced=fthd_irq102_fenced(sc,&cmd);
 sc->sc_irq102_disable_ok=(en==0 && v94==0 && fenced);
 if(sc->sc_irq102_disable_ok) {sc->sc_irq102_on=0;sc->sc_irq102_masked=0;}

 return sc->sc_irq102_disable_ok?0:EIO;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_irq102_disable(struct facetimehd_softc *sc, const char *why)
{
 uint64_t seq=fthd_lat70_transition(sc,2);
 int error=fthd_irq102_disable_lat70_impl(sc,why);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}

static int
fthd_irq102_enable(struct facetimehd_softc *sc)
{
 pcireg_t cmd,v94; uint32_t en;
 if((sc->sc_dev.dv_cfdata->cf_flags!=101 && sc->sc_dev.dv_cfdata->cf_flags!=102 && sc->sc_dev.dv_cfdata->cf_flags!=103) || sc->sc_irq102_touched ||
    !sc->sc_isp_mapped || !sc->sc_isp_started || sc->sc_ispsz<0x41028) return EIO;
 cmd=pci_conf_read(sc->sc_pc,sc->sc_tag,4);
 v94=pci_conf_read(sc->sc_pc,sc->sc_tag,0x94);
 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41004,4,BUS_SPACE_BARRIER_READ);
 en=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 if(cmd==0xffffffffU || v94!=0 || en!=0) return EIO;
 pci_conf_write(sc->sc_pc,sc->sc_tag,4,(cmd&0xffff)|PCI_COMMAND_INTERRUPT_DISABLE);
 if(!fthd_irq102_fenced(sc,&cmd)) return EIO;
 sc->sc_irq102_touched=1;
 fthd_reg97_write(sc,1,sc->sc_ispt,sc->sc_isph,0x41004,0xf8);
 bus_space_barrier(sc->sc_ispt,sc->sc_isph,0x41004,4,BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 en=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 if(en!=0xf8) goto fail;
 pci_conf_write(sc->sc_pc,sc->sc_tag,0x94,0x200);
 v94=pci_conf_read(sc->sc_pc,sc->sc_tag,0x94);
 if(v94!=0x200 || !fthd_irq102_fenced(sc,&cmd)) goto fail;
 sc->sc_irq102_on=1;

 return 0;
fail:
 (void)fthd_irq102_disable(sc,"enable-failed");
 return EIO;
}

/* Read-only correlation of ISP status with the function's INTx state. */
static int
fthd_irq102_observe(struct facetimehd_softc *sc, uint32_t pending)
{
 pcireg_t cmd, v90;
 int src, intx;
 cmd = 0;
 v90 = fthd_cam33_pread(sc, 0x90);
 if (!fthd_irq102_fenced(sc, &cmd) || v90==0xffffffffU) {
  fthd_irq102_disable(sc, "fence-lost");
  return EIO;
 }
 src = (pending & 0xf8) != 0;
 intx = (cmd & FTHD102_INTX_STATUS) != 0;
 sc->sc_irq102_samples++;
 if (src && intx) sc->sc_irq102_src_intx++;
 else if (src) sc->sc_irq102_src_nointx++;
 else if (intx) sc->sc_irq102_intx_nosrc++;
 if (((v90 & ~sc->sc_irq102_cfg90_seen) || src != intx) && sc->sc_irq102_prints < 16) {
  sc->sc_irq102_prints++;
 }
 sc->sc_irq102_cfg90_seen |= v90;
 return 0;
}

static int
fthd_ack94(struct facetimehd_softc *sc)
{
 uint32_t pending;
 if(!sc->sc_isp_mapped || sc->sc_ispsz<0x41028 || !sc->sc_isp_started ||
     (!sc->sc_capture88_attempted && !(sc->sc_dev.dv_cfdata->cf_flags >= 100 && sc->sc_service101_active))) return EIO;
 fthd_cam33_barrier(sc,2,sc->sc_ispt,sc->sc_isph,0x41000,4,BUS_SPACE_BARRIER_READ);
 pending=fthd_cam33_bread(sc,2,sc->sc_ispt,sc->sc_isph,0x41000);
 if(sc->sc_irq94_reads!=0xffffffffU)sc->sc_irq94_reads++;
 if(pending==0xffffffffU) {
  return EIO;
 }
 if(sc->sc_dev.dv_cfdata->cf_flags >= 94) {
  if(sc->sc_irq94_reads==1 || pending!=sc->sc_irq95_last) {
   if(sc->sc_irq95_changes!=0xffffffffU)sc->sc_irq95_changes++;
  }

  sc->sc_irq95_last=pending;
 }
 if(sc->sc_ack138.active) {
  struct fthd_ack138_stats *d=&sc->sc_ack138;
  fthd_count133a(&d->samples);d->status_or|=pending;d->wait_seen|=pending;
  if(pending&0xf0)fthd_count133a(&d->pending_samples);
 }
 sc->sc_irq94_seen|=pending;
 if(sc->sc_irq102_on && fthd_irq102_observe(sc,pending)) return EIO;
 if(pending&0xf0) {
  /* STAGE102: fthd_irq_work brackets the clear with 0x94=0 and 0x90=0x200. */
  if(sc->sc_irq102_on) {
   fthd_cam33_pwrite(sc,0x94,0);
   if(fthd_cam33_pread(sc,0x94)!=0) return EIO;
  }
  fthd_cam33_regwrite(sc, 1, sc->sc_ispt,sc->sc_isph,0x41024,pending);
  fthd_cam33_barrier(sc,2,sc->sc_ispt,sc->sc_isph,0x41024,4,BUS_SPACE_BARRIER_WRITE);
  if(sc->sc_irq102_on) {fthd_cam33_pwrite(sc,0x90,0x200);sc->sc_irq102_masked=1;}
  if(sc->sc_irq94_acks!=0xffffffffU)sc->sc_irq94_acks++;
 }
 return 0;
}

/* STAGE127: reuse only explicit firmware FREEs of original pipeline SHM.
 * No pointer in DDR. Persistent records0..3 and all later records are excluded.
 * One reuse per original record per restart epoch (2..100), bring-up only; never reclaim on STOP
 * alone. Ordering relies on the firmware's SHAREDMALLOC protocol, as in Linux.
 * Return1=reused,0=no eligible block,-1=invalid candidate/request snapshot.
 */
/* BULK65: one worker services an unacknowledged SHAREDMALLOC request.
 * The block is not returned to firmware until BOTH complete passes succeed.
 * Yield at the selected 2/4/16-KiB boundaries. pause133(site5) rechecks retained mappings,
 * DMA, channels and fence; revalidate the request/record before the next IO.
 * Do not recurse into ring service while this request is in progress.
 */
#define FTHD_BULK65_ROWS 64U
static struct facetimehd_softc *fthd_bulk65_owner;
static uint64_t fthd_bulk65_sequence;
static uint64_t fthd_bulk65_rows[FTHD_BULK65_ROWS][12];
static int fthd_pause133(struct facetimehd_softc *,unsigned int);

/* LAT66 comparison knob: host scalar only, before any camera initialization.
 * A copyin may sleep: revalidate idle/cold state afterwards. Never change
 * the quantum while the worker or any prepared engine can exist.
 */
static int
fthd_bulk66_mode(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,
    void *newp,size_t newlen)
{
 uint32_t value,q[4];int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc || !sc->sc_run110_registered)return ENXIO;
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x4c543636U;q[1]=1;q[2]=fthd_bulk66_chunk;
  q[3]=!!(sc->sc_native54_status[2] || sc->sc_session124 ||
      sc->sc_worker133 || sc->sc_pending131 || fthd_bulk65_sequence);
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(value) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&value,sizeof(value)))!=0)return error;
 if(value!=2048 && value!=4096 && value!=16384)return EINVAL;
 if(!sc->sc_run110_registered || sc->sc_run110_state!=1 || !sc->sc_fw_pending ||
     sc->sc_native54_status[2] || sc->sc_session124 || sc->sc_worker133 ||
     sc->sc_pending131 || sc->sc_video119_open || sc->sc_dma86 ||
     sc->sc_isp_started || sc->sc_active56_engine || fthd_bulk65_owner ||
     fthd_bulk65_sequence)return EBUSY;
 fthd_bulk66_chunk=value;return 0;
}

/* LAT71: optional automatic native EXPORT105 after successful STOP.
 * Mode1 preserves LAT70. Selection is a host scalar, cold-only. Private
 * capture and failed/incomplete native STOP retain their diagnostics. */
static uint32_t fthd_lat71_native_snapshots=0;

static int
fthd_lat71_mode(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,
    void *newp,size_t newlen)
{
 uint32_t value,q[4];int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc || !sc->sc_run110_registered)return ENXIO;
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x4c543731U;q[1]=1;q[2]=fthd_lat71_native_snapshots;
  q[3]=!!(sc->sc_native54_status[2] || sc->sc_session124 ||
      sc->sc_worker133 || sc->sc_pending131 || fthd_bulk65_sequence);
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(value) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&value,sizeof(value)))!=0)return error;
 if(value>1)return EINVAL;
 if(!sc->sc_run110_registered || sc->sc_run110_state!=1 || !sc->sc_fw_pending ||
     sc->sc_native54_status[2] || sc->sc_session124 || sc->sc_worker133 ||
     sc->sc_pending131 || sc->sc_video119_open || sc->sc_dma86 ||
     sc->sc_isp_started || sc->sc_active56_engine || fthd_bulk65_owner ||
     fthd_bulk65_sequence)return EBUSY;
 fthd_lat71_native_snapshots=value;return 0;
}

/* Node 70 phase 2 counts bytes actually sampled in completed_bytes. */
#define FTHD_REUSE_SAMPLE_PHASE 2U
#define FTHD_REUSE_SAMPLE_STRIDE 2048U
#define FTHD_REUSE_SAMPLE_BATCH 16U

static int
fthd_bulk65_pass(struct facetimehd_softc *sc,struct fthd_shm_record43 *r,
    uint32_t entry,uint32_t w[3],uint64_t rounded,unsigned int phase,unsigned int record)
{
 struct fthd_shm_record43 saved;
 uint32_t freed=sc->sc_freed88,reused=sc->sc_reused127;
 uint32_t arena=sc->sc_shm88_next,count=sc->sc_shm88_count;
 uint64_t seq,*row,begin,end,last,chunk;
 uint32_t pos,limit,offset,value;
 unsigned int quantum,since_pause=0;
 int error=EIO;
 KERNEL_ASSERT_LOCKED();
 if(fthd_bulk65_owner || !sc->sc_worker133 || sc->sc_run110_state!=3 ||
     sc->sc_pending131 || !sc->sc_cmd128_active || sc->sc_session124<2 ||
     sc->sc_session124>FTHD131_SESSIONS || !sc->sc_restart124_attempted ||
     sc->sc_requeue108_active || sc->sc_stop107_attempted || phase>FTHD_REUSE_SAMPLE_PHASE ||
     record<4 || record>6 || rounded<=r->base || rounded>sc->sc_fwsz ||
     rounded>fthd_limit125(sc) || (r->base&3) || (rounded&3) ||
     fthd_bulk65_sequence==~0ULL)return EIO;
 memcpy(&saved,r,sizeof(saved));
 seq=++fthd_bulk65_sequence;row=fthd_bulk65_rows[(seq-1)%FTHD_BULK65_ROWS];
 memset(row,0,12*sizeof(*row));row[0]=seq;row[1]=sc->sc_session124;
 row[2]=record;row[3]=phase;row[4]=rounded-r->base;row[5]=fthd_clock116();
 fthd_bulk65_owner=sc;
 quantum=fthd_bulk66_chunk;
 if (phase == FTHD_REUSE_SAMPLE_PHASE) {
  quantum = FTHD_REUSE_SAMPLE_STRIDE;
  fthd_cam33_barrier(sc, 1, sc->sc_fwt, sc->sc_fwh, r->base,
      rounded - r->base, BUS_SPACE_BARRIER_READ | BUS_SPACE_BARRIER_WRITE);
 }
 for(pos=r->base;pos<rounded;) {
  /* No aperture IO after a changed request or host allocation record. */
  if(fthd_bulk65_owner!=sc || memcmp(r,&saved,sizeof(saved)) ||
      sc->sc_freed88!=freed || sc->sc_reused127!=reused ||
      sc->sc_shm88_next!=arena || sc->sc_shm88_count!=count ||
      !sc->sc_cmd128_active || !fthd_same88(sc,entry,w))goto out;
  limit=(uint32_t)(rounded-pos>quantum?pos+quantum:rounded);
  begin=fthd_clock116();
  if (phase == FTHD_REUSE_SAMPLE_PHASE) {
   offset = pos;
   for (;;) {
    value = fthd_read88(sc, offset);
    row[11] += sizeof(uint32_t);
    if (value != 0) {
     goto out;
    }
    if (offset == limit - sizeof(uint32_t))
     break;
    offset = limit - sizeof(uint32_t);
   }
   pos = limit;
  } else for(;pos<limit;pos+=4) {
   if(phase) {if(fthd_read88(sc,pos))goto out;}
   else fthd_write88(sc,pos,0);
   row[11]+=4;
  }
  end=fthd_clock116();if(end<begin)goto out;
  chunk=end-begin;if(chunk>row[8])row[8]=chunk;
  if (phase == FTHD_REUSE_SAMPLE_PHASE && ++since_pause < FTHD_REUSE_SAMPLE_BATCH)
   continue;
  since_pause = 0;
  if(pos<rounded) {
   last=fthd_clock116();
   if(fthd_pause133(sc,5))goto out;
   end=fthd_clock116();if(end<last)goto out;
   row[7]++;if(end-last>row[9])row[9]=end-last;
  }
 }
 error=0;
out:
 row[10]=(uint32_t)error;row[6]=fthd_clock116();
 fthd_bulk65_owner=NULL;
 return error;
}

/* Cached host scalars only. row: seq,session,record,phase,bytes,begin,end,
 * yields,max_IO_chunk_ns,max_pause_ns,error,completed_bytes. No device reads. */
static int
fthd_bulk65_status(void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 const size_t bytes=(8+FTHD_BULK65_ROWS*12)*sizeof(uint64_t);
 uint64_t *snap;int error;
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 if(!oldp){*oldlenp=bytes;return 0;}
 if(*oldlenp<bytes){*oldlenp=bytes;return ENOMEM;}
 snap=malloc(bytes,M_DEVBUF,M_NOWAIT|M_ZERO);if(!snap)return ENOMEM;
 snap[0]=0x42554c4b3635ULL;snap[1]=1;snap[2]=FTHD_BULK65_ROWS;snap[3]=12;
 snap[4]=fthd_bulk65_sequence;snap[5]=fthd_bulk65_owner!=NULL;
 snap[6]=fthd_bulk66_chunk;snap[7]=fthd_clock116();
 memcpy(snap+8,fthd_bulk65_rows,sizeof(fthd_bulk65_rows));
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,bytes);
 free(snap,M_DEVBUF,bytes);return error;
}

static int
fthd_reuse127(struct facetimehd_softc *sc,uint32_t entry,uint32_t w[3],uint32_t *reply)
{
 static const uint32_t original_base[3]={0xb40000,0xda2000,0xf66000};
 struct fthd_shm_record43 *r,*other;
 unsigned int i,k;uint64_t end,rounded,lat64;
 if((sc->sc_session124<2 || sc->sc_session124>FTHD131_SESSIONS) || !sc->sc_restart124_attempted ||
     sc->sc_requeue108_active || sc->sc_stop107_attempted)return 0;
 for(i=4;i<7;i++) {
  if(!(sc->sc_freed88&(1U<<i)) || (sc->sc_reused127&(1U<<i)))continue;
  r=i==4?&sc->sc_shm75e:i==5?&sc->sc_shm79f:&sc->sc_shm80g;
  if(r->tag!=w[2])continue;
  if(r->request!=w[1])continue;
  if(i>=5 && r->request!=FTHD_CONFIG0_SHM_BYTES)return -1;
  end=(uint64_t)r->payload+r->request;rounded=((uint64_t)r->payload+w[1]+3)&~3ULL;
  if(!r->reserved || !r->prepared || !r->published || !r->request ||
      r->base!=original_base[i-4] || (r->base&4095) || r->base<0xb0c000 ||
      (uint64_t)r->base+64!=r->payload || end!=r->end ||
      rounded>sc->sc_shm88_next || rounded>sc->sc_fwsz ||
      rounded>fthd_limit125(sc))return -1;
  for(k=0;k<7+sc->sc_shm88_count;k++) {
   if(k==i)continue;
   other=k<4?&sc->sc_shm_records[k]:k==4?&sc->sc_shm75e:
       k==5?&sc->sc_shm79f:k==6?&sc->sc_shm80g:&sc->sc_shm88[k-7];
   if(other->published && r->base<other->end && other->base<rounded)return -1;
  }
  if(!fthd_same88(sc,entry,w))return -1;
  sc->sc_reused127|=1U<<i; /* A failed preparation is never retried. */

  lat64=fthd_lat64_begin(sc,8,i,rounded-r->base);
  if(fthd_bulk65_pass(sc,r,entry,w,rounded,0,i)) {fthd_lat64_end(lat64,EIO);return -1;}
  fthd_lat64_end(lat64,0);
  lat64=fthd_lat64_begin(sc,9,i,rounded-r->base);
  if(fthd_bulk65_pass(sc,r,entry,w,rounded,FTHD_REUSE_SAMPLE_PHASE,i)) {fthd_lat64_end(lat64,EIO);return -1;}
  fthd_lat64_end(lat64,0);
  if(!fthd_same88(sc,entry,w))return -1;
  r->request=w[1];r->end=r->payload+w[1];
  r->entry=entry;sc->sc_freed88&=~(1U<<i);*reply=r->payload;

  return 1;
 }
 return 0;
}

/* Source: 0 other, 1 runtime H2T ACK, 2 idle/drain,
 * 3 outer requeue loop, 4 before new H2T submission. */
static int
fthd_service175(struct facetimehd_softc *sc,unsigned int context)
{
 static const unsigned int channels[4]={5,0,6,4};
 struct fthd_channel39 *ch;
 struct fthd_shm_record43 *r;
 unsigned int c,b,j,i,found;
 int reused;
 uint32_t entry,w[3],off,reply,base,end,v;
 uint64_t first;
 if(fthd_bulk65_owner==sc || fthd_early68_owner==sc || fthd_cold72_owner==sc)return EBUSY; /* suspended request has one worker owner */
 if(sc->sc_stream152_started) {
  sc->sc_service175_last=fthd_clock116();
  if(!sc->sc_service175_n++)sc->sc_service175_first=sc->sc_service175_last;
 }
 if(!sc->sc_service101_active && sc->sc_dev.dv_cfdata->cf_flags >= 93 && fthd_ack94(sc)) return EIO;
 for(c=0;c<4;c++) {
  if(sc->sc_service101_active && (channels[c]==5 || channels[c]==4)) continue;
  ch=&sc->sc_channels[channels[c]];
  for(b=0;b<16;b++) {
   entry=ch->offset+ch->index*64;
   for(j=0;j<3;j++) w[j]=fthd_read88(sc,entry+j*4);
   first=0;
   if(channels[c]==4 && sc->sc_stream152_started) {
    first=fthd_clock116();
    if(sc->sc_read175_prev && first>=sc->sc_read175_prev &&
        first-sc->sc_read175_prev>sc->sc_read175_max) {
     sc->sc_read175_max=first-sc->sc_read175_prev;
     sc->sc_read175_max_end=first;
    }
    sc->sc_read175_prev=first;
    if(w[0]&1) {
     sc->sc_busy175_last=first;sc->sc_busy175_context=context;
     if(!sc->sc_busy175_n++)sc->sc_busy175_first=first;
    } else {
     sc->sc_ready175_context=context;sc->sc_slot175=ch->index;
    }
   }
   if(w[0]&1) break;
   /* Native lifetime is not limited by the bring-up total message budget.
    * Every call still services at most16 entries per channel (64 total). */
   if(sc->sc_stream122 && sc->sc_requeue108_active) {
    if(sc->sc_service88_count!=0xffffffffU)sc->sc_service88_count++;
   } else if(++sc->sc_service88_count>16384)return EIO;
   off=w[0]&~3U; reply=0;
   if(channels[c]==4) {
    if(fthd_return88(sc,entry,w,first)) return EIO;
    if(first) {
     sc->sc_service175_n=sc->sc_service175_first=0;
     sc->sc_busy175_n=sc->sc_busy175_first=sc->sc_busy175_last=0;
     sc->sc_busy175_context=0;
     sc->sc_read175_max=sc->sc_read175_max_end=0;
     sc->sc_pause176_begin=sc->sc_pause176_end=sc->sc_pause176_n=0;
     sc->sc_pause176_kind=0;
    }
    continue;
   }
   if(channels[c]==5) {
    if(off) {
     found=0;
     for(i=0;i<7+sc->sc_shm88_count;i++) {
      r=i<4?&sc->sc_shm_records[i]:i==4?&sc->sc_shm75e:i==5?&sc->sc_shm79f:
          i==6?&sc->sc_shm80g:&sc->sc_shm88[i-7];
      if(r->published && r->payload==off && !(sc->sc_freed88&(1U<<i))) {found=1;break;}
     }
     if(!found || !fthd_same88(sc,entry,w)) return EIO;
     sc->sc_freed88 |= 1U<<i;
    } else {
     reused=fthd_reuse127(sc,entry,w,&reply);
     if(reused<0) {
      return EIO;
     }
     if(!reused) {
     if(!w[1] || sc->sc_shm88_count>=8 || w[1]>fthd_limit125(sc)-FTHD88_ARENA-64) {
      return EIO;
     }
     base=(sc->sc_shm88_next+4095U)&~4095U;
     if(base<FTHD88_ARENA || (uint64_t)base+64+w[1]>fthd_limit125(sc) || (uint64_t)base+64+w[1]>sc->sc_fwsz) {
      return EIO;
     }
     end=base+64+w[1];
     r=&sc->sc_shm88[sc->sc_shm88_count];
     r->base=base;r->payload=base+64;r->end=end;r->request=w[1];r->tag=w[2];r->entry=entry;r->reserved=1;
     for(j=base;j<((end+3U)&~3U);j+=4) fthd_write88(sc,j,0);
     for(j=base;j<((end+3U)&~3U);j+=4) if(fthd_read88(sc,j)) return EIO;
     if(!fthd_same88(sc,entry,w)) return EIO;
     r->prepared=1;r->published=1;reply=r->payload;
     sc->sc_shm88_count++;sc->sc_shm88_next=(end+4095U)&~4095U;
     }
    }
   } else if(channels[c]==0) {
    if(!w[1] || w[1]>512 || !fthd_range88(sc,off,w[1])) return EIO;
    for(j=0;j<w[1];j++) {
     v=fthd_read88(sc,(off+j)&~3U);v=(v>>(((off+j)&3U)*8))&255;
     sc->sc_term_escaped[j]=(v>=32&&v<127)?v:'.';
    }
    sc->sc_term_escaped[w[1]]=0;
    if(!fthd_same88(sc,entry,w)) return EIO;
    if(sc->sc_debug96_phase) {
     sc->sc_debug96_terminal++;
    }
    fthd_cam24_event(sc,1,entry,w,off,sc->sc_term_escaped,w[1]);
   } else {
    if(!fthd_same88(sc,entry,w)) return EIO;
    fthd_cam24_event(sc,2,entry,w,off,NULL,0);
   }
   fthd_reply88(sc,ch,entry,reply,0);
  }
 }
 /* STAGE102: fthd_irq_work re-arms 0x94 after the ring pass. */
 if(sc->sc_irq102_masked && sc->sc_irq102_on) {pcireg_t fence;
  if(!fthd_irq102_fenced(sc,&fence)) return EIO;
  fthd_cam33_pwrite(sc,0x94,0x200);
  if(fthd_cam33_pread(sc,0x94)!=0x200) return EIO;
  sc->sc_irq102_masked=0;}
 return 0;
}

/* IRQ selection is a protocol predicate, independent of diagnostics. */
static int
fthd_service88(struct facetimehd_softc *sc)
{
 return fthd_service175(sc,0);
}

static int
fthd_runtime139(struct facetimehd_softc *sc,uint32_t entry,uint32_t address)
{
 return sc->sc_worker133 && sc->sc_video120_active && sc->sc_stream122 &&
     sc->sc_requeue108_active && sc->sc_ih134 && sc->sc_channels_valid &&
     sc->sc_channels[3].offset==0x808b00 && sc->sc_channels[3].size==64 &&
     sc->sc_channels[3].type==0 && sc->sc_channels[3].source==2 &&
     entry>=0x808b00 && entry<0x809b00 && !((entry-0x808b00)&63) &&
     (address==fthd_desc124(sc,0) || address==fthd_desc124(sc,1));
}

/* Cooperative post-CH_START waits; BULK65 site5 also yields at guarded
 * SHM chunk boundaries before reply. No sleep inside PRE/publication,
 * POST/copy or partial descriptor consumption. A separate
 * channel avoids queue/read wakeups shortening the requested minimum pause.
 * The worker retains every mapping/allocation; consumers may only move FIFO
 * cursors/stop flags while BKL is dropped. Firmware may change ring contents.
 * Sites:0 command ownership,1 settle,2 initial return,3 idle/drain,4 publication,5 BULK65.
 */
static int
fthd_pause133(struct facetimehd_softc *sc,unsigned int site)
{
 struct fthd_dma85_probe *dma=sc->sc_dma86;
 struct fthd_live111 *live=sc->sc_live111,*queue[8];
 bus_dmamap_t maps[2];caddr_t kva[2];
 bus_space_handle_t fw=sc->sc_fwh,isp=sc->sc_isph,mem=sc->sc_memh;
 bus_space_tag_t fwt=sc->sc_fwt,ispt=sc->sc_ispt,memt=sc->sc_memt;
 bus_dma_tag_t dmat=sc->sc_dmat;pci_chipset_tag_t pc=sc->sc_pc;pcitag_t tag=sc->sc_tag;
 bus_size_t fwsz=sc->sc_fwsz,ispsz=sc->sc_ispsz,memsz=sc->sc_memsz;
 int masked=sc->sc_irq102_masked;
 unsigned int epoch=sc->sc_session124,native=sc->sc_video120_active,i,tries;
 unsigned int indices[7],active=sc->sc_requeue108_active;
 uint64_t now,deadline;pcireg_t fence;int result,irqmode;
 unsigned int ackactive=sc->sc_ack139.active;
 uint32_t ackentry=sc->sc_ack139.entry,ackaddress=sc->sc_ack139.address;
 unsigned int seq_before,ready_before,timeouts_before;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_worker133) {
  fthd_cam33_mark(sc,19,1,0,1000,0);
  delay(1000);
  fthd_cam33_mark(sc,19,2,0,1000,0);
  return 0;
 } /* Historical direct-test path, same active delay. */
 if(site>5 || (site==5 && (fthd_bulk65_owner!=sc ||
     !sc->sc_cmd128_active || active || sc->sc_stop107_attempted)) || !sc->sc_run110_registered || !sc->sc_mapped || memsz<0xd000 ||
     sc->sc_run110_state!=3 || sc->sc_pending131 ||
     epoch>FTHD131_SESSIONS || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     !sc->sc_isp_started || fwsz<fthd_limit125(sc) || ispsz<0x41028 ||
     !sc->sc_channels_valid || sc->sc_num_channels!=7 || !sc->sc_irq102_on ||
     (site!=5 && sc->sc_irq102_masked) || !live || !sc->sc_queue112_ready || !dma ||
     !sc->sc_dma86_ready || !sc->sc_s2_map87_done || !sc->sc_dma87_synced)return EIO;
 if(ackactive && (site!=0 || !fthd_runtime139(sc,ackentry,ackaddress)))return EIO;
 for(i=0;i<8;i++){queue[i]=sc->sc_queue112[i];if(!queue[i])return EIO;}
 for(i=0;i<7;i++)indices[i]=sc->sc_channels[i].index;
 for(i=0;i<2;i++) {
  maps[i]=dma->buf[i].map;kva[i]=dma->buf[i].kva;
  if(!maps[i] || !kva[i] || !dma->buf[i].loaded)return EIO;
 }
 now=fthd_clock116();if(now>~0ULL-1000000ULL)return EIO;
 deadline=now+1000000ULL;sc->sc_pause133_site=site+1;
 if(site<5 && sc->sc_pauses133[site]!=0xffffffffU)sc->sc_pauses133[site]++;
 for(tries=0;tries<16;tries++) {
  irqmode=(site==3 || (site==0 && ackactive)) && sc->sc_ih134 && sc->sc_video120_active && sc->sc_stream122;
  if(irqmode) {
   seq_before=sc->sc_irq136_seq;ready_before=sc->sc_irq136_ready;
   timeouts_before=sc->sc_irq136_timeouts;
   if(ackactive)fthd_count133a(&sc->sc_ack139.windows);
   result=fthd_irqwait136(sc);
   if(ackactive) {
    if(result)fthd_count133a(&sc->sc_ack139.errors);
    else if(sc->sc_irq136_seq!=seq_before) {
     fthd_count133a(&sc->sc_ack139.irqs);sc->sc_ack139.seen|=sc->sc_probe135_pending&0xf0;
    } else if(sc->sc_irq136_ready!=ready_before)fthd_count133a(&sc->sc_ack139.ready);
    else if(sc->sc_irq136_timeouts!=timeouts_before)fthd_count133a(&sc->sc_ack139.timeouts);
    else fthd_count133a(&sc->sc_ack139.unclassified); /* Saturated diagnostic counters. */
   }
   if(result)return EIO;
   result=0;
  } else {
   uint64_t begin=sc->sc_stream152_started?fthd_clock116():0;
   if(site==4 || site==5) {
    /* STAGE178: one voluntary switch without a timer. Revalidate below. */
    yield();
    result=0;
   } else
    result=tsleep_nsec(&sc->sc_pauses133,PWAIT,"fthd133",deadline-now);
   if(begin) {
    uint64_t end=fthd_clock116();
    sc->sc_pause176_n++;
    if(end>=begin && end-begin>=sc->sc_pause176_end-sc->sc_pause176_begin) {
     sc->sc_pause176_begin=begin;sc->sc_pause176_end=end;
     sc->sc_pause176_kind=site+1;
    }
   }
  }
  KERNEL_ASSERT_LOCKED();
  /* Recheck identity/state before dereferencing any retained DMA metadata.
   * close/STOP and host FIFO cursor changes are deliberately allowed. */
  if(sc->sc_ack139.active!=ackactive || sc->sc_ack139.entry!=ackentry ||
      sc->sc_ack139.address!=ackaddress)return EIO;
  if(!sc->sc_worker133 || !sc->sc_run110_registered || !sc->sc_mapped ||
      sc->sc_memt!=memt || sc->sc_memh!=mem || sc->sc_memsz!=memsz ||
      sc->sc_fwt!=fwt || sc->sc_ispt!=ispt || sc->sc_dmat!=dmat ||
      sc->sc_pc!=pc || sc->sc_tag!=tag ||
      sc->sc_run110_state!=3 || sc->sc_pending131 ||
      sc->sc_session124!=epoch || (unsigned int)sc->sc_video120_active!=native ||
      sc->sc_dma86!=dma || sc->sc_live111!=live ||
      !sc->sc_fw_mapped || !sc->sc_isp_mapped || sc->sc_fwh!=fw || sc->sc_isph!=isp ||
      sc->sc_fwsz!=fwsz || sc->sc_ispsz!=ispsz || !sc->sc_isp_started ||
      !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
      !sc->sc_irq102_on || (site==5?sc->sc_irq102_masked!=masked:sc->sc_irq102_masked) ||
      !sc->sc_queue112_ready || !sc->sc_dma86_ready || !sc->sc_s2_map87_done ||
      !sc->sc_dma87_synced || (unsigned int)sc->sc_requeue108_active!=active)return EIO;
  for(i=0;i<8;i++)if(sc->sc_queue112[i]!=queue[i])return EIO;
  for(i=0;i<7;i++)if(sc->sc_channels[i].index!=indices[i])return EIO;
  for(i=0;i<2;i++)if(dma->buf[i].map!=maps[i] || dma->buf[i].kva!=kva[i] ||
      !dma->buf[i].loaded)return EIO;
  /* Do not invent a new invariant for undocumented rearm cfg94. The
   * established service path still masks/ACKs/rearms it on observed status. */
  if(!fthd_irq102_fenced(sc,&fence) || (fence&6)!=6)return EIO;
  if(result!=0 && result!=EWOULDBLOCK)return EIO;
  now=fthd_clock116();
  if(site==4 || site==5 || irqmode || now>=deadline){sc->sc_pause133_site=0;return 0;}
  if(result==0 && sc->sc_wakes133!=0xffffffffU)sc->sc_wakes133++;
 }
 return EIO; /* Repeated early wakes must not become an unbounded loop. */
}

static int
fthd_settle133(struct facetimehd_softc *sc)
{
 uint64_t start=fthd_clock116(),now=start,deadline;
 unsigned int passes=0;
 if(start>~0ULL-200000000ULL)return EIO;
 deadline=start+200000000ULL;
 if(!sc->sc_worker133) {
  for(passes=0;passes<200;passes++){if(fthd_service88(sc))return EIO;delay(1000);}
  return 0;
 }
 do {
  if(fthd_service88(sc) || fthd_pause133(sc,1))return EIO;
  passes++;now=fthd_clock116();
 } while(now<deadline && passes<200);
 if(now<deadline)return EIO;

 return 0;
}

/* STAGE133A: one bounded fast window per ownership wait. A timeout or
 * slow firmware still takes the guarded sleep path and the same2s deadline.
 * delay(100) is never placed inside command publication or DMA sync/copy. */
static void
fthd_count133a(unsigned int *value)
{
 if(*value!=0xffffffffU)(*value)++;
}

/* Elapsed ownership-wait time includes service and scheduling, not just
 * firmware time. Pending status is coincidence, never proof of ACK IRQ. */
static int
fthd_ack138_finish(struct facetimehd_softc *sc,int diag,int error,
    uint64_t start,unsigned int polls,int slept)
{
 static const uint64_t edge[7]={50000ULL,100000ULL,200000ULL,500000ULL,
     1000000ULL,2000000ULL,20000000ULL};
 struct fthd_ack138_stats *d=&sc->sc_ack138;uint64_t end,elapsed;unsigned int i;
 if(!diag)return error;
 d->active=0;
 if(polls>0xffffffffU-d->polls)d->polls=0xffffffffU;else d->polls+=polls;
 if(error){fthd_count133a(&d->errors);return error;}
 fthd_count133a(&d->done);
 fthd_count133a(slept?&d->slow:polls?&d->fast:&d->immediate);
 if(d->wait_seen&0xf0)fthd_count133a(&d->pending_waits);
 end=fthd_clock116();
 if(end<start){fthd_count133a(&d->clock_bad);return error;}
 elapsed=end-start;
 if(elapsed>~0ULL-d->total_ns)d->total_ns=~0ULL;else d->total_ns+=elapsed;
 if(elapsed>d->max_ns)d->max_ns=elapsed;
 for(i=0;i<7 && elapsed>=edge[i];i++);
 fthd_count133a(&d->bins[i]);
 return error;
}

static int
fthd_wait88(struct facetimehd_softc *sc,uint32_t entry,uint32_t address)
{
 unsigned int i,fast_polls=0,limit=sc->sc_worker133?2020U:2000U;uint32_t flags;int slept=0,error=EIO,diag,irqack;
 uint64_t start=fthd_clock116(),now;
 irqack=fthd_runtime139(sc,entry,address);diag=irqack;
 if(irqack){sc->sc_ack139.active=1;sc->sc_ack139.entry=entry;sc->sc_ack139.address=address;}
 if(diag){sc->sc_ack138.active=1;sc->sc_ack138.wait_seen=0;fthd_count133a(&sc->sc_ack138.waits);}
 if(sc->sc_worker133)fthd_count133a(&sc->sc_waits133a);
 for(i=0;i<=limit;i++) {
  if(fthd_service175(sc,irqack?1:0))goto out;
  flags=fthd_read88(sc,entry);
  if((flags&~3U)!=address)goto out;
  if(flags&1) {
   if(sc->sc_worker133)fthd_count133a(slept?&sc->sc_slow133a:
       fast_polls?&sc->sc_fast133a:&sc->sc_immediate133a);
   error=0;goto out;
  }
  now=fthd_clock116();
  if(sc->sc_worker133 && now-start>=2000000000ULL)break;
  /* At most20 requested100us delays AND at most2ms elapsed from entry.
   * Never open another fast window after sleeping. Service overhead counts
   * against the elapsed budget; it is not itself preempted by this bound. */
  if(sc->sc_worker133 && !irqack && !slept && fast_polls<20 && now-start<=1900000ULL) {
   fast_polls++;fthd_count133a(&sc->sc_polls133a);delay(100);continue;
  }
  if(i<limit) {
   slept=1;
   if(diag)fthd_count133a(&sc->sc_ack138.sleeps);
   if(fthd_pause133(sc,0))goto out;
  }
 }

out:
 sc->sc_ack139.active=0;
 return fthd_ack138_finish(sc,diag,error,start,fast_polls,slept);
}

/* STAGE91: six serialized controls, each retained in its own command block.
 * Blocks [0x112f100,0x112f250) are within the CH_START page, below SHM arena.
 * No retry or resource release, including on partial completion/timeout.
 */
static int
fthd_controls91(struct facetimehd_softc *sc)
{
 static const uint32_t ops[6]={0xb02,0xb03,0xb04,0xb05,0x300,0x20a};
 const uint32_t vals[6]={128,128,128,128,0,FTHD_AE_MIN_FPS*256U};

 struct fthd_channel39 *ch=&sc->sc_channels[1];
 unsigned int k,j,prior;uint32_t base,entry,bytes,tx[4],hdr,req,resp,expected;
 if(!sc->sc_start88_completed || !sc->sc_capture88_attempted ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || sc->sc_fwsz<FTHD88_LIMIT ||
     sc->sc_ispsz<0x41028 || ch->offset!=0x808700 || ch->size!=8 ||
     ch->type!=0 || ch->source!=1 || ch->index!=(sc->sc_dev.dv_cfdata->cf_flags==103?5:7) ||
     sc->sc_buf88_published[0] || sc->sc_buf88_published[1]) return EIO;

 for(k=0;k<6;k++) {
  base=FTHD88_CMD+0x100+k*0x40;bytes=k==4?12:16;
  entry=ch->offset+ch->index*64;
  prior=k+(sc->sc_dev.dv_cfdata->cf_flags==103?2:4);
  expected=sc->sc_prestart84[prior].base|1U;
  if(!sc->sc_prestart84[prior].completed || !sc->sc_prestart84[prior].published ||
      sc->sc_prestart84[prior].entry!=entry ||
      sc->sc_prestart84[prior].base>=FTHD88_DESC0 ||
      fthd_read88(sc,entry)!=expected) goto fail;
  tx[0]=0;tx[1]=ops[k];tx[2]=0;tx[3]=vals[k];
  for(j=0;j<4;j++) fthd_write88(sc,base+j*4,tx[j]);
  for(j=0;j<4;j++) if(fthd_read88(sc,base+j*4)!=tx[j]) goto fail;
  if(fthd_service88(sc) || fthd_read88(sc,entry)!=expected) goto fail;

  fthd_write88(sc,entry+4,bytes);fthd_write88(sc,entry+8,bytes);
  fthd_write88(sc,entry,base);ch->index=(ch->index+1)%ch->size;
  fthd_door88(sc,1);
  if(fthd_wait88(sc,entry,base)) goto fail;
  hdr=fthd_read88(sc,base+4);req=fthd_read88(sc,entry+4);resp=fthd_read88(sc,entry+8);

  if(fthd_read88(sc,base)!=0 || hdr!=ops[k] || req>bytes || resp>bytes ||
      fthd_read88(sc,entry)!=(base|1U)) goto fail;
 }

 return 0;
fail:
 return EIO;
}

static int
fthd_cam23_prepare_hw(struct facetimehd_softc *sc)
{
 static const uint32_t offsets[7]={0x800700,0x808700,0x808900,0x808b00,0x809b00,0x80ab00,0x80ad00};
 static const uint32_t sizes[7]={512,8,8,64,64,8,8};
 static const uint32_t types[7]={2,0,0,0,1,1,1}, sources[7]={0,1,1,2,3,3,2};
 struct fthd_channel39 *ch;
 unsigned int i,j,last,prior;uint32_t base,entry,tx[96];
 last=sc->sc_dev.dv_cfdata->cf_flags==103?8:10;
 prior=sc->sc_dev.dv_cfdata->cf_flags==103?1:3;
 if(sc->sc_dev.dv_cfdata->cf_flags==103 && (sc->sc_prestart84[9].attempted || sc->sc_prestart84[10].attempted)) return EIO;
 if(sc->sc_capture88_attempted || !sc->sc_s2_map87_done || !sc->sc_dma87_synced ||
     !sc->sc_dma86_ready || !sc->sc_dma86 || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     !sc->sc_isp_started || !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
     sc->sc_fwsz<FTHD88_LIMIT || sc->sc_ispsz<0x41028 ||
     !sc->sc_prestart84[last].completed || sc->sc_prestart84[last].end>FTHD88_DESC0 ||
     sc->sc_channels[1].index!=(sc->sc_dev.dv_cfdata->cf_flags==103?4:6) || sc->sc_channels[3].index || sc->sc_channels[4].index) return EIO;
 sc->sc_capture88_attempted=1;sc->sc_shm88_next=FTHD88_ARENA;
 if(sc->sc_dev.dv_cfdata->cf_flags >= 94) fthd_pci95(sc,"PRE_CAPTURE");
 for(i=0;i<7;i++) {
  ch=&sc->sc_channels[i];
  if(ch->offset!=offsets[i] || ch->size!=sizes[i] || ch->type!=types[i] ||
      ch->source!=sources[i] || ch->index>=ch->size) return EIO;
 }
 for(i=0;i<2;i++) if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map ||
     !sc->sc_dma86->buf[i].kva || sc->sc_dma86->isp_address[i]!=0xc0000000U+sc->sc_cam26_base*4096+i*FTHD85_BYTES) return EIO;

 for(i=0;i<2;i++) {
  base=FTHD88_DESC0+i*0x1000;
  memset(tx,0,sizeof(tx));tx[0]=1;tx[1]=1;tx[2]=fthd_cam25_address(sc,i);
  tx[8]=1;tx[9]=2;tx[10]=FTHD88_COOKIE+i; /* 64-bit cookie high word is zero */
  for(j=0;j<96;j++) fthd_write88(sc,base+j*4,tx[j]);
  for(j=0;j<96;j++) if(fthd_read88(sc,base+j*4)!=tx[j]) return EIO;
 }
 /* CH_START reuses slot6, whose prior FPSMAX command completed. */
 ch=&sc->sc_channels[1];entry=ch->offset+ch->index*64;
 if(!sc->sc_prestart84[prior].completed || !sc->sc_prestart84[prior].published ||
     sc->sc_prestart84[prior].entry!=entry ||
     fthd_read88(sc,entry)!=(sc->sc_prestart84[prior].base|1U)) return EIO;
 fthd_write88(sc,FTHD88_CMD,0);fthd_write88(sc,FTHD88_CMD+4,0x100);fthd_write88(sc,FTHD88_CMD+8,0);
 if(fthd_read88(sc,FTHD88_CMD) || fthd_read88(sc,FTHD88_CMD+4)!=0x100 || fthd_read88(sc,FTHD88_CMD+8)) return EIO;
 if(fthd_service88(sc)) return EIO;
 if(fthd_read88(sc,entry)!=(sc->sc_prestart84[prior].base|1U)) return EIO;
 sc->sc_cam23_prepared=1;

 return 0;
}

/* CAM54: these two S2 offsets are already written/read at boot by
 * fthd_isp_prepare. Linux labels their purpose Unknown. No guessed reset,
 * TLB invalidate command or broad config restore is introduced.
 */
static int
fthd_cam54_read(struct facetimehd_softc *sc,unsigned int slot,uint32_t off)
{
 uint32_t *q=sc->sc_cam54_status,v;
 if(slot>=32 || (off!=0xd108U && off!=0xd104U) ||
     !sc->sc_mapped || sc->sc_memsz<0xd10c)return EINVAL;
 q[16]=off;

 bus_space_barrier(sc->sc_memt,sc->sc_memh,off,4,BUS_SPACE_BARRIER_READ);
 v=bus_space_read_4(sc->sc_memt,sc->sc_memh,off);q[slot]=v;q[14]++;

 return v==0xffffffffU?EIO:0;
}
static int
fthd_cam54_late(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_cam54_status;int error;
 KERNEL_ASSERT_LOCKED();
 if(!q[2] || !q[6] || q[5] || q[4] || q[20] ||
     !sc->sc_isp_started || sc->sc_start88_published)return EBUSY;
 q[20]=1;q[21]=EIO;
 error=fthd_cam54_read(sc,18,0xd108);if(!error)error=fthd_cam54_read(sc,19,0xd104);
 if(!error && (q[18]!=8 || q[19]!=12))error=EIO;
 q[21]=(uint32_t)error;q[22]=!error;

 return error;
}

static int
fthd_capture88(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch;unsigned int i;uint32_t base,entry,value;uint64_t wait_start;
 if(sc->sc_cam23_prepare_attempted) {
  if(!sc->sc_cam23_prepared || sc->sc_cam23_prepare_error || sc->sc_cam23_next!=157 ||
      sc->sc_cam23_read_error || sc->sc_start88_published || sc->sc_start88_completed ||
      !sc->sc_capture88_attempted || !sc->sc_cam19_active || !sc->sc_dma86 ||
      !sc->sc_dma86_ready || !sc->sc_dma87_synced || !sc->sc_s2_map87_done ||
      !sc->sc_irq102_on || sc->sc_channels[1].index!=4 ||
      sc->sc_channels[3].index || sc->sc_channels[4].index)return EINVAL;
  ch=&sc->sc_channels[1];entry=ch->offset+ch->index*64;
  if(fthd_read88(sc,entry)!=(sc->sc_prestart84[1].base|1U))return EIO;
 } else {
 static const uint32_t offsets[7]={0x800700,0x808700,0x808900,0x808b00,0x809b00,0x80ab00,0x80ad00};
 static const uint32_t sizes[7]={512,8,8,64,64,8,8};
 static const uint32_t types[7]={2,0,0,0,1,1,1}, sources[7]={0,1,1,2,3,3,2};
 struct fthd_channel39 *ch;
 unsigned int i,j,last,prior;uint32_t base,entry,tx[96];
 last=sc->sc_dev.dv_cfdata->cf_flags==103?8:10;
 prior=sc->sc_dev.dv_cfdata->cf_flags==103?1:3;
 if(sc->sc_dev.dv_cfdata->cf_flags==103 && (sc->sc_prestart84[9].attempted || sc->sc_prestart84[10].attempted)) return EIO;
 if(sc->sc_capture88_attempted || !sc->sc_s2_map87_done || !sc->sc_dma87_synced ||
     !sc->sc_dma86_ready || !sc->sc_dma86 || !sc->sc_fw_mapped || !sc->sc_isp_mapped ||
     !sc->sc_isp_started || !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
     sc->sc_fwsz<FTHD88_LIMIT || sc->sc_ispsz<0x41028 ||
     !sc->sc_prestart84[last].completed || sc->sc_prestart84[last].end>FTHD88_DESC0 ||
     sc->sc_channels[1].index!=(sc->sc_dev.dv_cfdata->cf_flags==103?4:6) || sc->sc_channels[3].index || sc->sc_channels[4].index) return EIO;
 sc->sc_capture88_attempted=1;sc->sc_shm88_next=FTHD88_ARENA;
 if(sc->sc_dev.dv_cfdata->cf_flags >= 94) fthd_pci95(sc,"PRE_CAPTURE");
 for(i=0;i<7;i++) {
  ch=&sc->sc_channels[i];
  if(ch->offset!=offsets[i] || ch->size!=sizes[i] || ch->type!=types[i] ||
      ch->source!=sources[i] || ch->index>=ch->size) return EIO;
 }
 for(i=0;i<2;i++) if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map ||
     !sc->sc_dma86->buf[i].kva || sc->sc_dma86->isp_address[i]!=0xc0000000U+sc->sc_cam26_base*4096+i*FTHD85_BYTES) return EIO;

 for(i=0;i<2;i++) {
  base=FTHD88_DESC0+i*0x1000;
  memset(tx,0,sizeof(tx));tx[0]=1;tx[1]=1;tx[2]=fthd_cam25_address(sc,i);
  tx[8]=1;tx[9]=2;tx[10]=FTHD88_COOKIE+i; /* 64-bit cookie high word is zero */
  for(j=0;j<96;j++) fthd_write88(sc,base+j*4,tx[j]);
  for(j=0;j<96;j++) if(fthd_read88(sc,base+j*4)!=tx[j]) return EIO;
 }
 /* CH_START reuses slot6, whose prior FPSMAX command completed. */
 ch=&sc->sc_channels[1];entry=ch->offset+ch->index*64;
 if(!sc->sc_prestart84[prior].completed || !sc->sc_prestart84[prior].published ||
     sc->sc_prestart84[prior].entry!=entry ||
     fthd_read88(sc,entry)!=(sc->sc_prestart84[prior].base|1U)) return EIO;
 fthd_write88(sc,FTHD88_CMD,0);fthd_write88(sc,FTHD88_CMD+4,0x100);fthd_write88(sc,FTHD88_CMD+8,0);
 if(fthd_read88(sc,FTHD88_CMD) || fthd_read88(sc,FTHD88_CMD+4)!=0x100 || fthd_read88(sc,FTHD88_CMD+8)) return EIO;
 if(fthd_service88(sc)) return EIO;
 if(fthd_read88(sc,entry)!=(sc->sc_prestart84[prior].base|1U)) return EIO;
 }
 ch=&sc->sc_channels[1];entry=ch->offset+ch->index*64;
 if(fthd_cam54_late(sc)!=0)return EIO;
 if(fthd_cam31_late(sc)!=0)return EIO;

 fthd_write88(sc,entry+4,12);fthd_write88(sc,entry+8,8);fthd_write88(sc,entry,FTHD88_CMD);
 sc->sc_start88_published=1;ch->index=(ch->index+1)%ch->size;fthd_door88(sc,1);
 if(fthd_wait88(sc,entry,FTHD88_CMD)) return EIO;
 if(fthd_read88(sc,FTHD88_CMD+4)!=0x100 || fthd_read88(sc,entry+4)>12 || fthd_read88(sc,entry+8)>8) return EIO;
 sc->sc_start88_completed=1;
 if (sc->sc_dev.dv_cfdata->cf_flags < 88 ||
     sc->sc_dev.dv_cfdata->cf_flags == 102 ||
     sc->sc_dev.dv_cfdata->cf_flags == 103) {
  if(fthd_settle133(sc))return EIO;
 }
 if(sc->sc_dev.dv_cfdata->cf_flags >= 90 && fthd_controls91(sc)) return EIO;
 ch=&sc->sc_channels[3];
 for(i=0;i<2;i++) {
  base=FTHD88_DESC0+i*0x1000;entry=ch->offset+ch->index*64;
  if(fthd_read88(sc,entry)!=1 || fthd_read88(sc,entry+4) || fthd_read88(sc,entry+8)) return EIO;

  fthd_write88(sc,entry+4,0x180);fthd_write88(sc,entry+8,0x30000000);
  sc->sc_buf88_published[i]=1;fthd_write88(sc,entry,base);ch->index++;
  fthd_door88(sc,2);
  if(fthd_wait88(sc,entry,base)) return EIO;
 }
 wait_start=fthd_clock116();
 for(i=0;i<=5000;i++) {
  if(fthd_service88(sc)) return EIO;
  if(sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1]) break;
  if(sc->sc_worker133 && fthd_clock116()-wait_start>=5000000000ULL){i=5001;break;}
  if(i<5000 && fthd_pause133(sc,2))return EIO;
 }
 value=sc->sc_buf88_returned[0]+sc->sc_buf88_returned[1];

 if(value!=2) {
  if(sc->sc_dev.dv_cfdata->cf_flags >= 95) sc->sc_capture96_timeout=1;
  return EIO;
 }

 return 0;
}

/* STAGE96: DEBUG opcode 21 follows Linux fthd_debugfs.c/fthd_isp_debug_cmd.
 * Only after the bounded frame wait expired, never after a protocol failure.
 * Two retained pages, no retry. Each wait has <=20000 requested 1ms delays
 * (Linux DEBUG timeout is 20000ms); service/printing add elapsed time.
 * Diagnostic service may consume late frames; the capture result is preserved.
 */
#define FTHD96_DEBUG_BYTES 268U
static int
fthd_debug96(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch=&sc->sc_channels[2];
 struct fthd_cmd55_record *r;
 uint64_t start;
 uint32_t entry,base,flags,hdr,req,resp,expected;
 unsigned int q=0,i,j,completed=0;

 if(sc->sc_dev.dv_cfdata->cf_flags<95 || sc->sc_debug96_attempted ||
     !sc->sc_capture96_timeout || !sc->sc_capture88_attempted ||
     !sc->sc_start88_completed || !sc->sc_buf88_published[0] ||
     !sc->sc_buf88_published[1] || !sc->sc_dma86_ready ||
     !sc->sc_s2_map87_done || !sc->sc_dma87_synced ||
     !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
     !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
     sc->sc_fwsz<FTHD88_LIMIT || sc->sc_ispsz<0x41028 ||
     sc->sc_service88_count>=16384 || sc->sc_shm88_count>8 ||
     ch->offset!=0x808900 || ch->size!=8 || ch->type!=0 ||
     ch->source!=1 || ch->index!=0) {
  return EIO;
 }
 sc->sc_debug96_attempted=1;

 /* Reserve both pages before any service can allocate another SHM block. */
 start=((uint64_t)sc->sc_shm88_next+4095U)&~(uint64_t)4095U;

 if(start<FTHD88_ARENA || start+0x2000>FTHD88_LIMIT) goto fail;
 for(q=0;q<2;q++) {
  r=&sc->sc_debug96[q];

  if(r->attempted || r->reserved || r->published || r->completed) goto fail;
 }
 for(q=0;q<2;q++) {
  r=&sc->sc_debug96[q];r->base=(uint32_t)start+q*0x1000;
  r->end=r->base+0x1000;r->entry=ch->offset+q*64;r->reserved=1;
 }
 sc->sc_shm88_next=(uint32_t)start+0x2000;
 for(q=0;q<2;q++) {
  r=&sc->sc_debug96[q];base=r->base;entry=r->entry;r->attempted=1;
  sc->sc_debug96_phase=q+1;

  if(fthd_service88(sc)) goto fail;

  if(ch->index!=q || fthd_read88(sc,entry)!=1 ||
      fthd_read88(sc,entry+4) || fthd_read88(sc,entry+8)) goto fail;
  for(j=0;j<FTHD96_DEBUG_BYTES;j+=4)
   fthd_write88(sc,base+j,j==4?21U:j==8?1U:0U);

  for(j=0;j<FTHD96_DEBUG_BYTES;j+=4) {
   expected=j==4?21U:j==8?1U:0U;
   if(fthd_read88(sc,base+j)!=expected) goto fail;
  }

  if(fthd_read88(sc,entry)!=1 || fthd_read88(sc,entry+4) ||
      fthd_read88(sc,entry+8)) goto fail;

  fthd_write88(sc,entry+4,FTHD96_DEBUG_BYTES);fthd_write88(sc,entry+8,8);
  r->published=1;fthd_write88(sc,entry,base);ch->index=q+1;
  fthd_door88(sc,1);

  for(i=0;i<=20000;i++) {

   if(fthd_service88(sc)) goto fail;
   flags=fthd_read88(sc,entry);

   if((flags&~1U)!=base) goto fail;
   if(flags&1) break;
   if(i<20000) delay(1000);
  }

  if(i>20000) goto fail;
  hdr=fthd_read88(sc,base+4);req=fthd_read88(sc,entry+4);resp=fthd_read88(sc,entry+8);

  if(fthd_read88(sc,base)!=0 || hdr!=21 || req>FTHD96_DEBUG_BYTES || resp>8 ||
      fthd_read88(sc,entry)!=(base|1U)) goto fail;
  r->completed=1;completed++;

  for(i=0;i<(q?500U:1000U);i++) {

   if(fthd_service88(sc)) goto fail;
   delay(1000);
  }
 }
 sc->sc_debug96_phase=0;

 return 0;
fail:
 sc->sc_debug96_phase=0;

 return EIO;
}

/* STAGE89: bounded read-only diagnostic; no payload access or ring consumption. */
static void
fthd_snapshot89(struct facetimehd_softc *sc)
{
 unsigned int c,i,j,clear,shown;
 uint32_t entry,w[3];
 struct fthd_channel39 *ch;
 if (!sc->sc_channels_valid || !sc->sc_fw_mapped || sc->sc_fwsz < 0x80ab00) return;

 if(sc->sc_dev.dv_cfdata->cf_flags >= 94) {
  fthd_pci95(sc,"POST_CAPTURE");
 }

 for(c=3;c<=4;c++) {
  ch=&sc->sc_channels[c];
  if(ch->offset!=(c==3?0x808b00U:0x809b00U) || ch->size!=64 || ch->index>=64 ||
      ch->type!=(c==3?0U:1U) || ch->source!=(c==3?2U:3U)) {
   continue;
  }
  clear=shown=0;
  for(i=0;i<64;i++) {
   entry=ch->offset+i*64;
   for(j=0;j<3;j++) w[j]=fthd_read88(sc,entry+j*4);
   if(!(w[0]&1)) clear++;
   if(i==ch->index || i<2 || (shown<8 && (w[0]!=1 || w[1] || w[2]))) {
    shown++;
   }
  }
 }
}

/* Private numeric MIB: {CTL_HW, 0x4648, frame_index}. No hardware access.
 * Only immutable copies are exposed, never kernel addresses or live DMA.
 * Generation references protect sleeping copyouts; at most2 generations exist.
 */
static uint8_t *fthd_export105_data[2];
extern int (*fthd_export105_hook)(int *, u_int, void *, size_t *, void *, size_t);
/* BKL-protected, fixed capacity. A sleeping sysctl holds a generation reference. */
struct fthd_export129_generation {
 uint8_t *data[2];unsigned int used,refs,retired;
};
static struct fthd_export129_generation fthd_export129_slots[2];
static struct fthd_export129_generation *fthd_export129_current;
static void
fthd_release129(struct fthd_export129_generation *g)
{
 unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(!g || !g->used || !g->retired || g->refs)return;
 for(i=0;i<2;i++)if(g->data[i])free(g->data[i],M_DEVBUF,FTHD85_BYTES);
 memset(g,0,sizeof(*g));
}
static void
fthd_retire129(void)
{
 struct fthd_export129_generation *g=fthd_export129_current;
 KERNEL_ASSERT_LOCKED();
 fthd_export105_hook=NULL;fthd_export129_current=NULL;
 fthd_export105_data[0]=fthd_export105_data[1]=NULL;
 if(g){g->retired=1;fthd_release129(g);}
}

static int
fthd_export105(int *name, u_int n, void *oldp, size_t *oldlenp,
    void *newp, size_t newlen)
{
 struct fthd_export129_generation *g=fthd_export129_current;int error;
 if(newp || newlen) return EPERM;
 if(n!=1 || name[0]<0 || name[0]>1) return EINVAL;
 KERNEL_ASSERT_LOCKED();
 if(!g || !g->used || g->retired || !g->data[name[0]])return ENXIO;
 if(g->refs==0xffffffffU)return EBUSY;
 g->refs++;

 error=sysctl_rdstruct(oldp,oldlenp,NULL,g->data[name[0]],FTHD85_BYTES);

 g->refs--;fthd_release129(g);
 return error;
}
static void
fthd_snapshot105_lat70_impl(struct facetimehd_softc *sc)
{
 uint8_t *copy[2]={NULL,NULL}; unsigned int i,j;
 struct fthd_export129_generation *g=NULL;
 uint32_t before,after;
 if(fthd_export105_hook || fthd_export129_current || !sc->sc_dma86 ||
    !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
    !sc->sc_irq102_disable_ok || sc->sc_irq102_on) return;
 for(i=0;i<2;i++)if(!fthd_export129_slots[i].used){g=&fthd_export129_slots[i];break;}
 if(!g){return;}
 g->used=1;
 for(i=0;i<2;i++) {
  const uint8_t *src=(const uint8_t *)sc->sc_dma86->buf[i].kva;
  if(!src || !sc->sc_dma86->buf[i].loaded) goto fail;
  copy[i]=malloc(FTHD85_BYTES,M_DEVBUF,M_NOWAIT);
  if(!copy[i]) goto fail;
  before=2166136261U;
  for(j=0;j<FTHD85_BYTES;j++) before=(before^src[j])*16777619U;
  memcpy(copy[i],src,FTHD85_BYTES);
  after=2166136261U;
  for(j=0;j<FTHD85_BYTES;j++) after=(after^copy[i][j])*16777619U;
  if(before!=after || memcmp(src,copy[i],FTHD85_BYTES)) goto fail;
 }
 g->data[0]=copy[0];g->data[1]=copy[1];fthd_export129_current=g;
 fthd_export105_data[0]=copy[0];fthd_export105_data[1]=copy[1];
 membar_producer();
 fthd_export105_hook=fthd_export105;

 return;
fail:
 for(i=0;i<2;i++) if(copy[i]) free(copy[i],M_DEVBUF,FTHD85_BYTES);
 memset(g,0,sizeof(*g));
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static void
fthd_snapshot105(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat70_transition(sc,1);
 if(!fthd_lat71_native_snapshots && sc && sc->sc_run110_registered &&
     sc->sc_worker133 && sc->sc_video120_active &&
     sc->sc_stop107_completed==7 && sc->sc_irq102_disable_ok && !sc->sc_irq102_on) {
  uint64_t skipped=fthd_lat64_begin(sc,203,1,2ULL*FTHD85_BYTES);
  fthd_lat64_end(skipped,0);
  if(seq)fthd_lat64_end(seq,0);
  return;
 }
 fthd_snapshot105_lat70_impl(sc);
 if(seq)fthd_lat64_end(seq,0);
}

/* Bounded channel stop probe; retain every published resource, no retry.
 * Command completion is not a DMA quiescence or full pipeline shutdown proof.
 */
static int
fthd_stop107(struct facetimehd_softc *sc)
{
 static const uint32_t ops[7]={0x101,0x104,0xd01,0xd04,0xc114,0xc103,0xc101};
 struct fthd_channel39 *ch=&sc->sc_channels[1];
 uint32_t base,entry,expected,op,req,resp,hdr,w[3];
 unsigned int k,j;
 if(sc->sc_stop107_attempted || !sc->sc_start88_completed ||
    !sc->sc_capture88_attempted || !sc->sc_buf88_returned[0] ||
    !sc->sc_buf88_returned[1] || !sc->sc_irq102_on ||
    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_channels_valid ||
    sc->sc_fwsz<FTHD88_LIMIT || sc->sc_ispsz<0x41028 ||
    ch->offset!=0x808700 || ch->size!=8 || ch->index!=3 ||
    ch->type!=0 || ch->source!=1 || sc->sc_dev.dv_cfdata->cf_flags!=103 ||
    !sc->sc_prestart84[8].completed || !sc->sc_prestart84[8].published ||
    sc->sc_prestart84[8].entry!=0x8087c0) return EIO;
 sc->sc_stop107_attempted=1;
 for(k=0;k<7;k++) {
  op=ops[k];
  base=(sc->sc_shm88_next+4095U)&~4095U;
  if(base<FTHD88_ARENA || (uint64_t)base+4096>FTHD88_LIMIT) goto fail;
  /* Reserve permanently before any write, even if subsequent validation fails. */
  sc->sc_shm88_next=base+4096;
  entry=ch->offset+ch->index*64;
  /* Slots 3,4 then 5,6,7,0,1: STREAMMODE, START, controls 0..4. */
  expected=(k==0?sc->sc_prestart84[8].base:
      k==1?FTHD88_CMD:FTHD88_CMD+0x100+(k-2)*0x40)|1U;
  if(fthd_service88(sc) || fthd_read88(sc,entry)!=expected) goto fail;
  for(j=0;j<3;j++) fthd_write88(sc,base+j*4,j==1?op:0);
  for(j=0;j<3;j++) if(fthd_read88(sc,base+j*4)!=(j==1?op:0)) goto fail;
  if(fthd_read88(sc,entry)!=expected) goto fail;

  fthd_write88(sc,entry+4,12);fthd_write88(sc,entry+8,k?12:8);
  fthd_write88(sc,entry,base);ch->index=(ch->index+1)%ch->size;
  fthd_door88(sc,1);
  if(fthd_wait88(sc,entry,base)) goto fail;
  for(j=0;j<3;j++) w[j]=fthd_read88(sc,entry+j*4);
  hdr=fthd_read88(sc,base+4);req=w[1];resp=w[2];
  if(w[0]!=(base|1U) || req>12 || resp>(k?12U:8U) || hdr!=op ||
     fthd_read88(sc,base)!=0 || !fthd_same88(sc,entry,w) ||
     fthd_read88(sc,base+4)!=hdr) goto fail;
  sc->sc_stop107_completed++;
 }

 return 0;
fail:
 return EIO;
}

/* STAGE116: submit each POST-completed buffer independently; no requeue
 * from inside return/service callbacks, so acknowledgement and copies finish
 * before any new PRE or descriptor rewrite. All resources remain retained. */
static uint64_t
fthd_clock116(void)
{
 struct timespec t;
 nanouptime(&t);
 return (uint64_t)t.tv_sec*1000000000ULL+(uint64_t)t.tv_nsec;
}
/* Called only from the outer requeue loop, under BKL. Once observed,
 * no further PRE or publication is allowed; existing DMA remains retained. */
static void
fthd_observe118(struct facetimehd_softc *sc)
{
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_stop118_requested || sc->sc_stop118_observed)return;
 sc->sc_stop118_observed=1;
 sc->sc_stop118_cutoff=sc->sc_submit116[0]+sc->sc_submit116[1];
 sc->sc_stop118_returns=sc->sc_requeue108_returned;
}
/* Any one published buffer must return, even while the other keeps moving. */
static int
fthd_watch122(struct facetimehd_softc *sc)
{
 uint64_t now;
 if(!sc->sc_stream122)return 0;
 now=fthd_clock116();
 for(unsigned int id=0;id<2;id++) {
  if(sc->sc_requeue108_published[id] && !sc->sc_buf88_returned[id] &&
      now-sc->sc_pending122_ns[id]>5000000000ULL) {
   return EIO;
  }
 }
 return 0;
}
static int
fthd_submit116(struct facetimehd_softc *sc,unsigned int id,unsigned int ordinal)
{
 struct fthd_channel39 *ch=&sc->sc_channels[3];
 uint32_t tx[96],base,entry,expected,cookie;
 uint64_t *r,published_ns;unsigned int j,slot;
 if(id>1 || ordinal>=fthd_total122(sc) || !sc->sc_single116 || sc->sc_stop118_observed ||
     !sc->sc_buf88_returned[id] || sc->sc_submit116[id]>=fthd_perbuf122(sc) ||
     sc->sc_done116[id]!=sc->sc_submit116[id] || ch->index>=64) return EIO;
 base=fthd_desc124(sc,id);
 r=ordinal<1022?&sc->sc_trace114[2+ordinal*8]:NULL;
 slot=ch->index;entry=ch->offset+slot*64;expected=sc->sc_slot116[slot];
 if(fthd_read88(sc,entry)!=expected ||
     (expected==1 && (fthd_read88(sc,entry+4)||fthd_read88(sc,entry+8)))) return EIO;
 /* This buffer alone has returned through POST/copy/return-list ACK. */
 sc->sc_requeue108_published[id]=0;
 sc->sc_buf88_returned[id]=0;sc->sc_buf88_nonzero[id]=0;
 if(sc->sc_cam19_active) {
  sc->sc_cam19_seed[id]=(id?0x5aU:0xa5U)^(sc->sc_submit116[id]+1U);
  memset(sc->sc_dma86->buf[id].kva,(int)sc->sc_cam19_seed[id],FTHD85_BYTES);
 } else memset(sc->sc_dma86->buf[id].kva,0,FTHD85_BYTES);
 bus_dmamap_sync(sc->sc_dmat,sc->sc_dma86->buf[id].map,0,FTHD85_BYTES,
     BUS_DMASYNC_PREREAD|BUS_DMASYNC_PREWRITE);
 if(fthd_cam27_flush(sc,id,0))return EIO;
 cookie=fthd_cookie124(sc)+2*(sc->sc_submit116[id]+1)+id;
 memset(tx,0,sizeof(tx));tx[0]=1;tx[1]=1;tx[2]=sc->sc_dma86->isp_address[id];
 tx[8]=1;tx[9]=2;tx[10]=cookie;
 for(j=0;j<96;j++) fthd_write88(sc,base+j*4,tx[j]);
 for(j=0;j<96;j++) if(fthd_read88(sc,base+j*4)!=tx[j]) return EIO;
 if(fthd_service175(sc,4) || fthd_read88(sc,entry)!=expected ||
     (expected==1 && (fthd_read88(sc,entry+4)||fthd_read88(sc,entry+8)))) return EIO;
 fthd_write88(sc,entry+4,0x180);fthd_write88(sc,entry+8,0x30000000);
 published_ns=fthd_clock116();
 sc->sc_pending122_ns[id]=published_ns;
 if(r) {
  r[0]=ordinal+1;r[1]=id;r[2]=cookie;r[3]=sc->sc_ready116[id];
  r[4]=published_ns;sc->sc_trace114[1]=ordinal+1;
 }
 sc->sc_cookie116[id]=cookie;sc->sc_submit116[id]++;
 sc->sc_requeue108_published[id]=1;
 sc->sc_series109_round=(ordinal+1)/2;
 sc->sc_slot116[slot]=base|1U;
 fthd_write88(sc,entry,base);ch->index=(ch->index+1)%64;
 if(!ch->index)sc->sc_series109_h2t_wraps++;
 fthd_door88(sc,2);
 if(fthd_wait88(sc,entry,base)) return EIO;
 if(r)r[5]=fthd_clock116();

 return 0;
}
/* STAGE133B: bounded native idle/drain observation under BKL. Each empty
 * window must fall back to the existing guarded sleep. Return handling is
 * still owned by service88; no PRE/publication here and no watchdog reset. */
static int
fthd_idle133b(struct facetimehd_softc *sc)
{
 unsigned int i,before=sc->sc_requeue108_returned,stopped=sc->sc_stop118_observed;
 uint64_t start,now;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_worker133 || !sc->sc_video120_active || !sc->sc_stream122)
  return fthd_pause133(sc,3);
 if(sc->sc_run110_state!=3 || sc->sc_pending131 || !sc->sc_requeue108_active)return EIO;
 start=fthd_clock116();fthd_count133a(&sc->sc_windows133b);
 for(i=0;i<=20;i++) {
  if(fthd_service175(sc,2) || fthd_watch122(sc))return EIO;
  fthd_observe118(sc);
  if(sc->sc_requeue108_returned!=before || sc->sc_stop118_observed!=stopped ||
      (sc->sc_stop118_observed && sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1])) {
   fthd_count133a(&sc->sc_hits133b);return 0;
  }
  /* STAGE137: registered native IRQ route skips the active2ms poll.
   * Keep one service/watch/STOP pass before the existing guarded wait. */
  if(sc->sc_ih134)break;
  now=fthd_clock116();
  if(i==20 || now-start>1900000ULL)break;
  fthd_count133a(&sc->sc_polls133b);delay(100);
 }
 fthd_count133a(&sc->sc_sleeps133b);
 return fthd_pause133(sc,3);
}

static int
fthd_requeue108(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch=&sc->sc_channels[3];
 unsigned int i,submitted=0,next=0,id,idle=0,before;
 unsigned int first_h2t=ch->index;
 int second=sc->sc_session124>=2;
 if(sc->sc_series109_round || sc->sc_series109_h2t_wraps || sc->sc_series109_t2h_wraps ||
    sc->sc_requeue108_attempted || sc->sc_requeue108_active || sc->sc_requeue108_returned || sc->sc_stop107_attempted ||
    !sc->sc_start88_completed || !sc->sc_capture88_attempted ||
    !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
    !sc->sc_buf88_published[0] || !sc->sc_buf88_published[1] ||
    !sc->sc_irq102_on || !sc->sc_dma86 || !sc->sc_dma86_ready ||
    !sc->sc_s2_map87_done || !sc->sc_dma87_synced ||
    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
    !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
    sc->sc_fwsz<FTHD88_LIMIT || sc->sc_ispsz<0x41028 ||
    sc->sc_dev.dv_cfdata->cf_flags!=103 ||
    ch->offset!=0x808b00 || ch->size!=64 || ch->type!=0 || ch->source!=2 || ch->index>=64 || (!second && ch->index!=2) ||
    (!second && sc->sc_channels[1].index!=3) || (second && sc->sc_channels[1].index!=(2U+37U*(sc->sc_session124-2U)+30U)%8U) || sc->sc_channels[4].offset!=0x809b00 ||
    sc->sc_channels[4].size!=64 || sc->sc_channels[4].type!=1 ||
    sc->sc_channels[4].source!=3 || sc->sc_channels[4].index>=64) return EIO;
 sc->sc_requeue108_attempted=1;
 for(i=0;i<2;i++) {
  if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map || !sc->sc_dma86->buf[i].kva ||
      sc->sc_dma86->isp_address[i]!=0xc0000000U+sc->sc_cam26_base*4096+i*FTHD85_BYTES ||
      fthd_read88(sc,ch->offset+((first_h2t+62+i)%64)*64)!=(fthd_desc124(sc,i)+1)) goto fail;
  sc->sc_cookie116[i]=fthd_cookie124(sc)+i;sc->sc_submit116[i]=sc->sc_done116[i]=0;
  if(!sc->sc_ready116[i])sc->sc_ready116[i]=fthd_clock116();
 }
 if(second) {
  for(i=0;i<64;i++)if(!(sc->sc_slot116[i]&1) ||
      fthd_read88(sc,ch->offset+i*64)!=sc->sc_slot116[i])goto fail;
 } else for(i=0;i<64;i++)sc->sc_slot116[i]=i<2?FTHD88_DESC0+i*0x1000+1:1;
 sc->sc_single116=1;sc->sc_requeue108_active=1;

 while(sc->sc_stream122 || sc->sc_requeue108_returned<1022 || submitted<1022) {
  before=sc->sc_requeue108_returned;
  if(fthd_service175(sc,3))goto fail;
  if(sc->sc_requeue108_returned!=before)idle=0;
  if(fthd_watch122(sc))goto fail;
  if(sc->sc_stream122 && submitted>=FTHD122_TOTAL && !sc->sc_stop118_requested) {
   sc->sc_stop118_requested=1;
  }
  fthd_observe118(sc);
  if(sc->sc_stop118_observed) {
   if(sc->sc_requeue108_returned==submitted &&
       sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1])break;
   if(++idle>5000)goto fail;
   before=sc->sc_requeue108_returned;
   if(fthd_idle133b(sc))goto fail;
   if(sc->sc_requeue108_returned!=before)idle=0;
   continue;
  }
  for(i=0;i<2;i++) {
   id=(next+i)%2;
   if(sc->sc_buf88_returned[id] && sc->sc_submit116[id]<fthd_perbuf122(sc))break;
  }
  if(i<2) {
   if(fthd_submit116(sc,id,submitted))goto fail;
   next=id^1U;submitted++;idle=0;
   /* Yield after every second independent publication; no per-frame allocation.
    * No CPU access to outstanding DMA while BKL is released. */
   if(!(submitted%2)) {
    uint64_t *r=submitted<=1022?&sc->sc_trace114[2+(submitted-1)*8]:NULL;
    if(r)r[6]=fthd_clock116();
    if(sc->sc_run110_state==3) {
     if(sc->sc_worker133){if(fthd_pause133(sc,4))goto fail;}
     else (void)tsleep_nsec(sc,PWAIT,"fthd110",1000000ULL);
    }
    if(r)r[7]=fthd_clock116();
   }
   continue;
  }
  if(!sc->sc_stream122 && sc->sc_requeue108_returned==1022 && submitted==1022)break;
  if(++idle>5000)goto fail;
  before=sc->sc_requeue108_returned;
  if(fthd_idle133b(sc))goto fail;
  if(sc->sc_requeue108_returned!=before)idle=0;
 }
 fthd_observe118(sc); /* Also cover a stop accepted during the final yield. */
 if(sc->sc_requeue108_returned!=submitted ||
     sc->sc_done116[0]!=sc->sc_submit116[0] || sc->sc_done116[1]!=sc->sc_submit116[1] ||
     !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
     ch->index!=(first_h2t+submitted)%64 || sc->sc_series109_h2t_wraps!=(first_h2t+submitted)/64)goto fail;
 if(sc->sc_stop118_observed) {
  if(submitted!=sc->sc_stop118_cutoff)goto fail;
  sc->sc_stop118_drained=1;
 } else {
  if(sc->sc_stream122 || submitted!=1022 || sc->sc_submit116[0]!=511 || sc->sc_submit116[1]!=511 ||
      sc->sc_series109_h2t_wraps!=16 || sc->sc_series109_t2h_wraps<8)goto fail;
 }
 return 0;
fail:
 return EIO;
}

static int
fthd_cam19_warmup(struct facetimehd_softc *sc)
{
 struct fthd_channel39 *ch=&sc->sc_channels[3];
 unsigned int i,submitted=0,id,idle=0;
 unsigned int first_h2t=ch->index;uint64_t start=fthd_clock116();
 int second=sc->sc_session124>=2,rv;uint64_t now;uint32_t *trace=sc->sc_cam33_status;
 if(!sc->sc_cam19_active || sc->sc_stream122 || sc->sc_session124 || sc->sc_worker133 || sc->sc_single116 || sc->sc_series109_round || sc->sc_series109_h2t_wraps || sc->sc_series109_t2h_wraps ||
    sc->sc_requeue108_attempted || sc->sc_requeue108_active || sc->sc_requeue108_returned || sc->sc_stop107_attempted ||
    !sc->sc_start88_completed || !sc->sc_capture88_attempted ||
    !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
    !sc->sc_buf88_published[0] || !sc->sc_buf88_published[1] ||
    !sc->sc_irq102_on || !sc->sc_dma86 || !sc->sc_dma86_ready ||
    !sc->sc_s2_map87_done || !sc->sc_dma87_synced ||
    !sc->sc_fw_mapped || !sc->sc_isp_mapped || !sc->sc_isp_started ||
    !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
    sc->sc_fwsz<FTHD88_LIMIT || sc->sc_ispsz<0x41028 ||
    sc->sc_dev.dv_cfdata->cf_flags!=103 ||
    ch->offset!=0x808b00 || ch->size!=64 || ch->type!=0 || ch->source!=2 || ch->index>=64 || (!second && ch->index!=2) ||
    (!second && sc->sc_channels[1].index!=3) || (second && sc->sc_channels[1].index!=(2U+37U*(sc->sc_session124-2U)+30U)%8U) || sc->sc_channels[4].offset!=0x809b00 ||
    sc->sc_channels[4].size!=64 || sc->sc_channels[4].type!=1 ||
    sc->sc_channels[4].source!=3 || sc->sc_channels[4].index>=64) return EIO;
 sc->sc_requeue108_attempted=1;
 for(i=0;i<2;i++) {
  if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map || !sc->sc_dma86->buf[i].kva ||
      sc->sc_dma86->isp_address[i]!=0xc0000000U+sc->sc_cam26_base*4096+i*FTHD85_BYTES ||
      fthd_read88(sc,ch->offset+((first_h2t+62+i)%64)*64)!=(fthd_desc124(sc,i)+1)) goto fail;
  sc->sc_cookie116[i]=fthd_cookie124(sc)+i;sc->sc_submit116[i]=sc->sc_done116[i]=0;
  if(!sc->sc_ready116[i])sc->sc_ready116[i]=fthd_clock116();
 }
 if(second) {
  for(i=0;i<64;i++)if(!(sc->sc_slot116[i]&1) ||
      fthd_read88(sc,ch->offset+i*64)!=sc->sc_slot116[i])goto fail;
 } else for(i=0;i<64;i++)sc->sc_slot116[i]=i<2?FTHD88_DESC0+i*0x1000+1:1;
 sc->sc_single116=1;sc->sc_requeue108_active=1;

 for(unsigned int round=0;round<4;round++) {
  if(fthd_clock116()-start>20000000000ULL ||
      !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
      sc->sc_done116[0]!=round || sc->sc_done116[1]!=round)goto fail;
  for(id=0;id<2;id++) {
   if(fthd_submit116(sc,id,submitted))goto fail;
   submitted++;
  }
  trace[4]=1;trace[12]=round+1;trace[18]++;
  fthd_cam33_mark(sc,4,1,0,0,0);
  for(idle=0;idle<=5000;idle++) {
   trace[13]=idle;trace[14]++;
   fthd_cam33_mark(sc,1,1,0,0,0);
   rv=fthd_service175(sc,3);
   fthd_cam33_mark(sc,1,2,0,0,(uint32_t)rv);
   if(rv)goto fail;
   if(sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1])break;
   trace[15]++;fthd_cam33_mark(sc,2,1,0,0,0);
   now=fthd_clock116();
   fthd_cam33_mark(sc,2,2,0,0,(uint32_t)now);
   if(now-start>20000000000ULL || idle==5000)goto fail;
   trace[16]++;fthd_cam33_mark(sc,3,1,0,0,0);
   rv=fthd_pause133(sc,3);
   fthd_cam33_mark(sc,3,2,0,0,(uint32_t)rv);
   if(rv)goto fail;
  }
  fthd_cam33_mark(sc,5,2,0,0,0);trace[4]=0;trace[21]++;
  if(sc->sc_done116[0]!=round+1 || sc->sc_done116[1]!=round+1)goto fail;
 }
 if(submitted!=8 || sc->sc_requeue108_returned!=8 ||
     sc->sc_submit116[0]!=4 || sc->sc_submit116[1]!=4 ||
     sc->sc_done116[0]!=4 || sc->sc_done116[1]!=4 ||
     ch->index!=10 || sc->sc_channels[1].index!=3 ||
     !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1])goto fail;

 return 0;
fail:
 trace[17]=EIO;fthd_cam33_mark(sc,5,2,0,0,EIO);trace[4]=0;

 return EIO;
}

/* Private one-shot control, all access serialized by the kernel lock.
 * Numeric MIB {CTL_HW,0x4649,0}: read eight uint32_t status words.
 * Numeric MIB {CTL_HW,0x4649,1}: write integer1, no old buffer.
 * Added reads: node2 header+pixels; node3 header only, latest frame.
 * Gate in kern_sysctl.c checks root and acquires the kernel lock.
 * The hook/softc are permanent; detach is refused after registration.
 */
/* STAGE119: native video(4) discovery only. No capture callbacks yet.
 * All entry points run under the MI video layer's kernel lock. Opening or
 * querying this interface never starts firmware, DMA, or the private worker.
 * Non-NULL start_read rejects reads explicitly instead of letting MI sleep.
 */
/* STAGE146: experimental CPU-only MMAP,never DMA/firmware memory.
 * The MI mappage ABI has no unmap notification. Once any page has escaped,
 * quarantine the WHOLE allocation until reboot,even if mmap later fails.
 * At most four buffers can escape over the boot lifetime. Never reuse their
 * offsets: UVM may cache device pages independently of our callback.
 * No detach after registration. STAGE149 adds explicit diagnostic DONE;
 * STAGE151 adds bounded real-frame copies; pages never become DMA targets.
 * STREAMON remains disabled; root diagnostic11 starts one64-frame session. */
/* Process-context absolute DONE readiness;MI filter never calls hardware. */
static void
fthd_video150_notify(struct facetimehd_softc *sc)
{
 int eof,error;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_ACTIVE56
 if(fthd_active56_paused(sc)) {
  if(sc->sc_video119_child)video_mmap_state(sc->sc_video119_child,0,0,0);
  wakeup(&sc->sc_dq153_busy);return;
 }
#endif

 eof=sc->sc_mmap154_eof;error=sc->sc_mmap154_error;
 if(sc->sc_mmap151_mode) {
  if(sc->sc_run110_state==5||sc->sc_mmap151_error) {
   eof=1;error=sc->sc_run110_error?sc->sc_run110_error:EIO;
  } else if(sc->sc_stream152_stopping){eof=1;error=ECANCELED;}
  else if(sc->sc_run110_state==4)eof=1;
 }
 if(sc->sc_video119_child)
  video_mmap_state(sc->sc_video119_child,error?0:(size_t)sc->sc_done149_count*fthd_frame_bytes(sc),eof,error);
 wakeup(&sc->sc_dq153_busy);
}
/*
 * The first, kernel-only page holds the pager. The following pages are
 * the existing CPU capture buffer. A base pointer survives the driver's
 * active/retired transfers and saved frontend state without another table.
 */
struct fthd_capture_object {
	struct uvm_object uobj;
	struct refcnt refs;
	struct mutex lock;
	unsigned int vmrefs;
	dev_t lease_dev;
	int retired;		/* no fresh attaches from the queue */
	int orphaned;		/* queue reference released with live mappings */
	unsigned int serial;
	voff_t base;
};
CTASSERT(sizeof(struct fthd_capture_object) <= PAGE_SIZE);

/* Prototype-wide wired allocation limit, including in-flight allocations. */
static struct mutex fthd_capture_lock = MUTEX_INITIALIZER(IPL_NONE);
static unsigned int fthd_capture_live, fthd_capture_serial;
static unsigned int fthd_capture_frees, fthd_capture_orphans;
static unsigned int fthd_capture_queue_drops;
static unsigned int fthd_capture_last_orphan, fthd_capture_last_free;

static struct fthd_capture_object *
fthd_capture_header(void *pixels)
{
	return (struct fthd_capture_object *)((char *)pixels - PAGE_SIZE);
}

static void
fthd_capture_reference(struct uvm_object *uobj)
{
	struct fthd_capture_object *buf = (struct fthd_capture_object *)uobj;

	mtx_enter(&buf->lock);
	KASSERT(buf->vmrefs > 0);
	refcnt_take(&buf->refs);
	buf->vmrefs++;
	mtx_leave(&buf->lock);
}

static void
fthd_capture_release(struct uvm_object *uobj)
{
	struct fthd_capture_object *buf = (struct fthd_capture_object *)uobj;

	if (refcnt_rele(&buf->refs)) {
		unsigned int serial = buf->serial;
		int orphaned = buf->orphaned;

		uvm_obj_destroy(uobj);
		km_free(buf, PAGE_SIZE + FTHD85_BYTES, &kv_any, &kp_zero);
		mtx_enter(&fthd_capture_lock);
		fthd_capture_live--;
		fthd_capture_frees++;
		if (orphaned) {
			fthd_capture_orphans--;
			fthd_capture_last_free = serial;
		}
		mtx_leave(&fthd_capture_lock);
	}
}

static void
fthd_capture_detach(struct uvm_object *uobj)
{
	struct fthd_capture_object *buf = (struct fthd_capture_object *)uobj;
	dev_t dev;
	int last;

	mtx_enter(&buf->lock);
	KASSERT(buf->vmrefs > 0);
	dev = buf->lease_dev;
	last = --buf->vmrefs == 0 && !buf->retired;
	mtx_leave(&buf->lock);
	if (last)
		udv_video157_mapping_drop(dev);
	fthd_capture_release(uobj);
}

static boolean_t
fthd_capture_flush(struct uvm_object *uobj, voff_t start, voff_t end, int flags)
{
	return TRUE;
}

/* Resolve only the requested page, relative to this buffer's original offset. */
static int
fthd_capture_fault(struct uvm_faultinfo *ufi, vaddr_t va, vm_page_t *pages,
    int npages, int center, vm_fault_t type, vm_prot_t access, int flags)
{
	struct vm_map_entry *entry = ufi->entry;
	struct uvm_object *uobj = entry->object.uvm_obj;
	struct fthd_capture_object *buf = (struct fthd_capture_object *)uobj;
	vm_prot_t prot = entry->protection;
	voff_t delta;
	paddr_t pa;
	int error = EACCES;

	va += (vaddr_t)center * PAGE_SIZE;
	if (UVM_ET_ISCOPYONWRITE(entry) || (prot & PROT_EXEC) ||
	    (access & ~prot) || va < entry->start || va >= entry->end ||
	    entry->offset < buf->base)
		goto out;
	delta = entry->offset - buf->base;
	if (delta >= FTHD85_BYTES || va - entry->start >= FTHD85_BYTES - delta)
		goto out;
	delta += va - entry->start;
	if (!pmap_extract(pmap_kernel(), (vaddr_t)buf + PAGE_SIZE + delta, &pa))
		goto out;
	error = pmap_enter(ufi->orig_map->pmap, va, pa, prot, PMAP_CANFAIL | prot);
out:
	uvmfault_unlockall(ufi, entry->aref.ar_amap, uobj);
	pmap_update(ufi->orig_map->pmap);
	if (error == ENOMEM) {
		uvm_wait("fthdpg");
		return ERESTART;
	}
	return error;
}

static const struct uvm_pagerops fthd_capture_ops = {
	.pgo_reference = fthd_capture_reference,
	.pgo_detach = fthd_capture_detach,
	.pgo_fault = fthd_capture_fault,
	.pgo_flush = fthd_capture_flush
};

static void *
fthd_capture_alloc(unsigned int slot)
{
	struct fthd_capture_object *buf;

	unsigned int serial;

	mtx_enter(&fthd_capture_lock);
	if (fthd_capture_live >= 8 || fthd_capture_serial == UINT_MAX) {
		mtx_leave(&fthd_capture_lock);
		return NULL;
	}
	fthd_capture_live++;
	serial = ++fthd_capture_serial;
	mtx_leave(&fthd_capture_lock);
	buf = km_alloc(PAGE_SIZE + FTHD85_BYTES, &kv_any, &kp_zero, &kd_nowait);
	if (buf == NULL) {
		mtx_enter(&fthd_capture_lock);
		fthd_capture_live--;
		mtx_leave(&fthd_capture_lock);
		return NULL;
	}
	buf->serial = serial;
	buf->base = (voff_t)slot * FTHD85_BYTES;
	mtx_init(&buf->lock, IPL_NONE);
	refcnt_init(&buf->refs);	/* queue owns the initial reference */
	uvm_obj_init(&buf->uobj, &fthd_capture_ops, 1);
	return (char *)buf + PAGE_SIZE;
}

static void
fthd_capture_put(void *pixels)
{
	fthd_capture_release(&fthd_capture_header(pixels)->uobj);
}

/* Remove the queue owner. A saved serial is sufficient for restart audits.
 * Mapping and queue references remain independent until the final put. */
static void
fthd_capture_drop_queue(void *pixels)
{
	struct fthd_capture_object *buf = fthd_capture_header(pixels);
	int mapped;
	dev_t dev;

	mtx_enter(&buf->lock);
	KASSERT(!buf->retired && !buf->orphaned);
	buf->retired = 1;
	mapped = buf->vmrefs != 0;
	dev = buf->lease_dev;
	mtx_enter(&fthd_capture_lock);
	fthd_capture_queue_drops++;
	if (mapped) {
		buf->orphaned = 1;
		fthd_capture_orphans++;
		fthd_capture_last_orphan = buf->serial;
	}
	mtx_leave(&fthd_capture_lock);
	mtx_leave(&buf->lock);
	if (mapped)
		udv_video157_mapping_drop(dev);
	fthd_capture_put(pixels);
}

static void
fthd_video145_release_lat70_impl(struct facetimehd_softc *sc)
{
 unsigned int i,n=sc->sc_pool145_count;
 KERNEL_ASSERT_LOCKED();
 /* No pointer escapes camera151: BKL and no sleep protect copy vs close. */
 sc->sc_mmap154_eof=sc->sc_mmap154_error=0;
 sc->sc_mmap151_mode=0;
 sc->sc_stream152_started=sc->sc_stream152_stopping=0;
 sc->sc_dq153_generation++;
 if (sc->sc_pool146_exposed)
  KASSERT(n && sc->sc_pool146_retired_count + n <= 4);
 for (i = 0; i < n; i++) {
  void *pixels = sc->sc_pool145[i];
  KASSERT(pixels != NULL);
  if (sc->sc_pool146_exposed)
   sc->sc_retired_serial[sc->sc_pool146_retired_count++] =
       fthd_capture_header(pixels)->serial;
  sc->sc_pool145[i] = NULL;
  fthd_capture_drop_queue(pixels);
 }

 memset(sc->sc_queue147,0,sizeof(sc->sc_queue147));
 sc->sc_queue147_head=sc->sc_queue147_count=sc->sc_queue147_mask=0;

 memset(sc->sc_done149,0,sizeof(sc->sc_done149));memset(sc->sc_done149_seq,0,sizeof(sc->sc_done149_seq));
 memset(sc->sc_done162_us,0,sizeof(sc->sc_done162_us));
 sc->sc_done149_head=sc->sc_done149_count=sc->sc_done149_mask=0;
 sc->sc_pool145_count=0;sc->sc_pool146_exposed=0;
 fthd_video150_notify(sc);
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static void
fthd_video145_release(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat70_transition(sc,3);
 fthd_video145_release_lat70_impl(sc);
 if(seq)fthd_lat64_end(seq,0);
}
#ifdef FTHD_VM158
static int
fthd_status158(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[8];
 KERNEL_ASSERT_LOCKED();if(suser(curproc)||newp||newlen)return EPERM;
 q[0]=1;q[1]=sc->sc_refault158_hits;q[2]=sc->sc_refault158_closed;
 q[3]=sc->sc_refault158_slot;q[4]=sc->sc_refault158_page;
 q[5]=sc->sc_pool146_retired_count;q[6]=sc->sc_pool145_count;q[7]=0;
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}
#endif
static caddr_t
fthd_video146_mappage(void *v,off_t off,int prot)
{
 struct facetimehd_softc *sc=v;
 unsigned int slot,index;size_t within;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered||!sc->sc_video119_open||sc->sc_pool145_busy||
     sc->sc_video120_busy)return NULL;
 /* UVM may call mappage lazily on the first user access AFTER capture starts.
  * These are retained CPU pages, never device DMA targets. BKL protects the
  * pool; permit faults throughout this explicitly active MMAP session. */
 if(sc->sc_mmap151_mode) {
  if(!sc->sc_video120_active||sc->sc_run110_state<2||sc->sc_run110_state>4)return NULL;
 } else if(sc->sc_worker133||sc->sc_pending131||
     (sc->sc_run110_state!=1&&sc->sc_run110_state!=4))return NULL;
 /* A write-first fault can request WRITE alone on an RW mapping.
  * Current CPU buffers support it;retired158 remains strictly READ-only. */
 if(off<0||(off&PAGE_MASK)||!(prot&(PROT_READ|PROT_WRITE))||
     (prot&~(PROT_READ|PROT_WRITE)))return NULL;
 /* Bound before division/narrowing. Allocation size is page aligned. */
 if((uint64_t)off>=4ULL*FTHD85_BYTES)return NULL;
 slot=(unsigned int)((uint64_t)off/FTHD85_BYTES);
 if(slot<sc->sc_pool146_retired_count)return NULL;
 index=slot-sc->sc_pool146_retired_count;
 if(index>=sc->sc_pool145_count||!sc->sc_pool145[index])return NULL;
 within=(size_t)((uint64_t)off%FTHD85_BYTES);

 sc->sc_pool146_exposed|=1U<<index;
 return (caddr_t)sc->sc_pool145[index]+within;
}

static struct uvm_object *
fthd_capture_attach(void *cookie, dev_t dev, off_t off, vsize_t size, int prot)
{
	struct facetimehd_softc *sc = cookie;
	struct fthd_capture_object *buf;
	unsigned int slot, index;
	int already_mapped;

	KERNEL_ASSERT_LOCKED();
	if (off < 0 || (off & PAGE_MASK) || !size || (size & PAGE_MASK) ||
	    (uint64_t)off >= 4ULL * FTHD85_BYTES ||
	    size > FTHD85_BYTES - (uint64_t)off % FTHD85_BYTES)
		return NULL;
	/* The legacy restart checks consume a VM157 per-unit receipt.
	 * Registration may sleep; resolve the active pool only afterwards. */
	if (udv_video157_mapping_hold(dev) != 0)
		return NULL;
	slot = (uint64_t)off / FTHD85_BYTES;
	if (slot < sc->sc_pool146_retired_count)
		goto reject;
	index = slot - sc->sc_pool146_retired_count;
	if (index >= sc->sc_pool145_count || !sc->sc_pool145[index])
		goto reject;
	buf = fthd_capture_header(sc->sc_pool145[index]);
	if (buf->base != (voff_t)slot * FTHD85_BYTES)
		goto reject;
	/* Reuse the active-pool admission checks and the exposure bitmap. */
	if (fthd_video146_mappage(cookie, off, prot) == NULL)
		goto reject;
	mtx_enter(&buf->lock);
	already_mapped = buf->vmrefs != 0;
	if (!already_mapped)
		buf->lease_dev = dev;
	buf->vmrefs++;
	refcnt_take(&buf->refs);
	mtx_leave(&buf->lock);
	if (already_mapped)
		udv_video157_mapping_drop(dev);
	return &buf->uobj;
reject:
	udv_video157_mapping_drop(dev);
	return NULL;
}

#ifdef FTHD_VM157
extern int udv_video157_reclaim_begin(unsigned int);
extern void udv_video157_reclaim_end(unsigned int);
extern void udv_video157_status(unsigned int,uint32_t *);
static int
fthd_reclaim157_lat70_impl(struct facetimehd_softc *sc)
{
 unsigned int i,j,n=sc->sc_pool146_retired_count,unit;int error;
 KERNEL_ASSERT_LOCKED();
 if(!n)return 0;
 if(!sc->sc_video119_child)return ENXIO;
 if(sc->sc_pool145_count||sc->sc_pool145_busy||sc->sc_worker133||sc->sc_pending131||sc->sc_video120_busy||sc->sc_dq153_busy||sc->sc_stream152_started||sc->sc_stream152_stopping||
     (sc->sc_run110_state!=1&&sc->sc_run110_state!=4))return EBUSY;
 if(n>4||sc->sc_queue147_count||sc->sc_done149_count)return EIO;
 for(i=0;i<n;i++){
  if(!sc->sc_retired_serial[i])return EIO;
  for(j=0;j<i;j++)if(sc->sc_retired_serial[j]==sc->sc_retired_serial[i])return EIO;
 }
 unit=sc->sc_video119_child->dv_unit;
 error=udv_video157_reclaim_begin(unit);
 if(error){if(error==EBUSY&&sc->sc_vm157_busy!=(unsigned int)-1)sc->sc_vm157_busy++;return error;}
 sc->sc_pool145_busy=1;
 memset(sc->sc_retired_serial, 0, sizeof(sc->sc_retired_serial));
 sc->sc_pool146_retired_count=0;sc->sc_dq153_generation++;
 if(sc->sc_vm157_reclaims!=(unsigned int)-1)sc->sc_vm157_reclaims++;
 if(sc->sc_vm157_freed<=(unsigned int)-1-n)sc->sc_vm157_freed+=n;else sc->sc_vm157_freed=(unsigned int)-1;
 sc->sc_vm157_bytes+=(uint64_t)n*FTHD85_BYTES;
 udv_video157_reclaim_end(unit);sc->sc_pool145_busy=0;

 return 0;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_reclaim157(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat70_transition(sc,10);
 int error=fthd_reclaim157_lat70_impl(sc);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}
static int
fthd_status157(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[16];
 KERNEL_ASSERT_LOCKED();if(suser(curproc)||newp||newlen)return EPERM;
 if(!sc->sc_video119_child)return ENXIO;
 udv_video157_status(sc->sc_video119_child->dv_unit,q);
 q[8]=1;q[9]=sc->sc_pool146_retired_count;q[10]=sc->sc_pool145_count;
 q[11]=sc->sc_vm157_reclaims;q[12]=sc->sc_vm157_freed;q[13]=(uint32_t)sc->sc_vm157_bytes;
 q[14]=sc->sc_vm157_busy;q[15]=(uint32_t)(sc->sc_vm157_bytes>>32);
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}
#endif
static int fthd_video119_admit(void *,int,int *,uint8_t *,void (*)(void *),void *);
static int fthd_meta54_prepare(struct facetimehd_softc *,unsigned int);
/* First and retained MMAP starts require a dense CPU pool queued in order. */
static int
fthd_pool145_ordered(struct facetimehd_softc *sc)
{
 unsigned int i, j, n = sc->sc_pool145_count;
 unsigned int mask;

 if (n != 2 && n != 3)
  return 0;
 mask = (1U << n) - 1;
 if (sc->sc_pool146_exposed != mask || sc->sc_queue147_mask != mask ||
     sc->sc_queue147_head || sc->sc_queue147_count != n)
  return 0;
 for (i = 0; i < 4; i++) {
  if (i >= n) {
   if (sc->sc_pool145[i])
    return 0;
   continue;
  }
  if (!sc->sc_pool145[i] || sc->sc_queue147[i] != i)
   return 0;
  for (j = 0; j < i; j++)
   if (sc->sc_pool145[i] == sc->sc_pool145[j])
    return 0;
 }
 return 1;
}

static int
fthd_pool145_retired_valid(struct facetimehd_softc *sc, unsigned int n)
{
 unsigned int i, j;

 if (n > 4 || sc->sc_pool146_retired_count != n)
  return 0;
 for (i = 0; i < 4; i++) {
  if ((sc->sc_retired_serial[i] != 0) != (i < n))
   return 0;
  for (j = 0; i < n && j < i; j++)
   if (sc->sc_retired_serial[i] == sc->sc_retired_serial[j])
    return 0;
 }
 return 1;
}

static int fthd_video152_streamoff(void *, int);

static int
fthd_pool_idle(const struct facetimehd_softc *sc)
{
 return !sc->sc_pool145_busy && !sc->sc_stream152_started &&
     !sc->sc_stream152_stopping && !sc->sc_dq153_busy &&
     !sc->sc_worker133 && !sc->sc_pending131 && !sc->sc_video120_busy &&
     (sc->sc_run110_state == 1 || sc->sc_run110_state == 4);
}

static void
fthd_pool_release_request(struct facetimehd_softc *sc)
{
 fthd_video145_release(sc);
#ifdef FTHD_IO59
 fthd_io59_reqzero(sc);
#endif
}

static int
fthd_video145_reqbufs_lat70_impl(void *v,struct v4l2_requestbuffers *r)
{
 struct facetimehd_softc *sc=v;
 void *candidate[4]={NULL,NULL,NULL,NULL};
 unsigned int i,count;int admission;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(r->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE||r->memory!=V4L2_MEMORY_MMAP||
     r->flags||r->reserved[0]||r->reserved[1]||r->reserved[2])return EINVAL;
 /* A zero count ends a running capture as well. Let the streamoff
  * callback finish STOP and drain before releasing the queue owner. */
 if (r->count == 0 && sc->sc_stream152_started) {
  if (sc->sc_pool145_busy || sc->sc_dq153_busy ||
      sc->sc_video120_busy || sc->sc_stream152_stopping)
   return EBUSY;
  admission = fthd_video152_streamoff(sc, r->type);
  if (admission != 0)
   return admission;
 }
 /* A positive request may replace an idle queue. Release it before
  * rearm, which expects an empty pool. Existing mappings own their refs.
  * On a later allocation error the retired queue is already released. */
 if (r->count && sc->sc_pool145_count) {
  if (!fthd_pool_idle(sc))
   return EBUSY;
  fthd_pool_release_request(sc);
 }
#ifdef FTHD_IO59
 if(r->count && sc->sc_io59_status[23] && sc->sc_meta54_status[2]==3 &&
     (admission=fthd_io59_rearm(sc))!=0)return admission;
#endif
 if(r->count && (admission=fthd_meta54_prepare(sc,1))!=0)return admission;
 if (!fthd_pool_idle(sc))
  return EBUSY;
 /* Ordinary cold MMAP path through the second retained restart. */
 count = r->count == 0 ? 0 : 2;
 if (r->count == 3 && !sc->sc_auto55_status[2] && !sc->sc_active56_status[2] &&
     !sc->sc_recover54_status[9] &&
     ((!sc->sc_session124 && sc->sc_run110_state == 1) ||
     (sc->sc_session124 == 1 && sc->sc_first54_status[13] == 4 &&
     (sc->sc_pool146_retired_count == 3 || sc->sc_pool145_triple_reclaimed)) ||
     (sc->sc_session124 == 2 && sc->sc_pool145_triple_reclaimed &&
     sc->sc_repeat54_status[32+4] == 1 && sc->sc_repeat54_status[32+13] == 2 &&
     sc->sc_repeat54_status[32+7] == 3)))
  count = 3;
 if(count) {
  if(sc->sc_pool145_count)return EBUSY;
  if(sc->sc_queue147_count||sc->sc_queue147_mask||sc->sc_queue147_head||
      sc->sc_done149_count||sc->sc_done149_mask||sc->sc_done149_head)return EIO;
#ifdef FTHD_VM157
  if (sc->sc_session124 == 1 && sc->sc_pool146_retired_count == 3 &&
      sc->sc_mmap54_status[50] == 1 && sc->sc_mmap54_status[51] == 1 &&
      sc->sc_mmap54_status[14] == 3 && sc->sc_first54_status[13] == 4) {
   admission = fthd_reclaim157(sc);
   if (admission)
    return admission;
   sc->sc_pool145_triple_reclaimed = 1;
   sc->sc_mmap54_status[14] = 0;
  }
  if(sc->sc_pool146_retired_count && !sc->sc_native54_status[2]){int reclaim=fthd_reclaim157(sc);if(reclaim&&reclaim!=EBUSY)return reclaim;}
#endif
  if(sc->sc_pool146_retired_count>4||count>4-sc->sc_pool146_retired_count)return ENOSPC;
  for(i=0;i<4;i++)if(sc->sc_pool145[i])return EIO;
  if(FTHD85_BYTES&PAGE_MASK)return EINVAL;
  sc->sc_pool145_busy=1;
  for(i=0;i<count;i++) {
   candidate[i]=fthd_capture_alloc(sc->sc_pool146_retired_count+i);
   if(!candidate[i]) {
    while(i)fthd_capture_put(candidate[--i]);
    sc->sc_pool145_busy=0;return ENOMEM;
   }
   if(!sc->sc_run110_registered||!sc->sc_video119_open||
       sc->sc_worker133||sc->sc_pending131||sc->sc_video120_busy||
       (sc->sc_run110_state!=1&&sc->sc_run110_state!=4)||sc->sc_pool145_count) {
    unsigned int j;
    for(j=0;j<=i;j++)fthd_capture_put(candidate[j]);
    sc->sc_pool145_busy=0;return EBUSY;
   }
  }
  for(i=0;i<count;i++)sc->sc_pool145[i]=candidate[i];
  sc->sc_pool145_count=count;sc->sc_pool145_busy=0;
 } else {
  fthd_pool_release_request(sc);
 }

 memset(r,0,sizeof(*r));r->type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
 r->memory=V4L2_MEMORY_MMAP;r->count=count;
 r->capabilities=V4L2_BUF_CAP_SUPPORTS_MMAP;
 return 0;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_video145_reqbufs(void *v,struct v4l2_requestbuffers *r)
{
 uint64_t seq=fthd_lat70_transition((struct facetimehd_softc *)v,4);
 int error=fthd_video145_reqbufs_lat70_impl(v,r);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}
static int
fthd_video145_querybuf(void *v,struct v4l2_buffer *b)
{
 struct facetimehd_softc *sc=v;unsigned int index=b->index;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(b->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE||index>=sc->sc_pool145_count||index>=4)return EINVAL;
 if(!sc->sc_pool145[index])return EIO;
 memset(b,0,sizeof(*b));b->index=index;b->type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
 b->memory=V4L2_MEMORY_MMAP;b->length=FTHD85_BYTES;
 b->m.offset=(sc->sc_pool146_retired_count+index)*FTHD85_BYTES;b->field=V4L2_FIELD_NONE;
 if(sc->sc_pool146_exposed&(1U<<index))b->flags=V4L2_BUF_FLAG_MAPPED;
 if(sc->sc_queue147_mask&(1U<<index))b->flags|=V4L2_BUF_FLAG_QUEUED;
 if(sc->sc_done149_mask&(1U<<index)) {
  b->flags|=V4L2_BUF_FLAG_DONE;b->bytesused=fthd_frame_bytes(sc);b->sequence=sc->sc_done149_seq[index];
 }
 return 0;
}

/* QBUF changes only metadata,not pixels. Indexes preserve submission order.
 * STAGE151 worker may consume it between syscalls; all mutations hold BKL.
 * The producer never sleeps while holding a pool pointer. */
static int
fthd_video147_qbuf(void *v,struct v4l2_buffer *b)
{
 struct facetimehd_softc *sc=v;
 struct v4l2_buffer result;
 unsigned int index=b->index,position;
 int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(b->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE||b->memory!=V4L2_MEMORY_MMAP||
     index>=sc->sc_pool145_count||index>=4)return EINVAL;
 if(sc->sc_pool145_busy||sc->sc_video120_busy||sc->sc_stream152_stopping)return EBUSY;
 if(!sc->sc_mmap151_mode && (sc->sc_worker133||sc->sc_pending131||
     (sc->sc_run110_state!=1&&sc->sc_run110_state!=4)))return EBUSY;
 if(sc->sc_mmap151_mode && (!sc->sc_video120_active||
     sc->sc_run110_state<2||sc->sc_run110_state>4))return EBUSY;
 if(!sc->sc_pool145[index])return EIO;
 if((sc->sc_queue147_mask|sc->sc_done149_mask)&(1U<<index))return EBUSY;
 /*
  * video(1) can reuse QBUF's returned descriptor with a new index.
  * Treat its echoed status as input metadata; the masks above own queue state.
  */
 if((b->flags&~(V4L2_BUF_FLAG_MAPPED|V4L2_BUF_FLAG_QUEUED|
     V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC))||b->reserved2||b->request_fd)return EINVAL;
 if(sc->sc_queue147_head>=4||sc->sc_queue147_count>=sc->sc_pool145_count||
     sc->sc_queue147_count>=4)return EIO;
 memset(&result,0,sizeof(result));
 result.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;result.index=index;
 if((error=fthd_video145_querybuf(sc,&result))!=0)return error;
 position=(sc->sc_queue147_head+sc->sc_queue147_count)%4;
 sc->sc_done162_us[index]=0;
 sc->sc_queue147[position]=index;sc->sc_queue147_count++;
 sc->sc_queue147_mask|=1U<<index;
 result.flags|=V4L2_BUF_FLAG_QUEUED;*b=result;

 return 0;
}

/* STAGE149 explicit diagnostic completion only. Numeric root-only control10
 * accepts149,not STREAMON. Cannot run after the first real camera session.
 * Pattern bytes are public test data,not camera frames or a privacy guarantee.
 * One call consumes one queued index;at most8 completions over the boot. */
static int
fthd_synthetic149(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 unsigned int index,position,seq;int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp||oldp||*oldlenp||!newp||newlen!=sizeof(command))return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=149)return EINVAL;
 /* copyin may sleep:all mutable conditions are checked AFTER it. */
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(sc->sc_run110_state!=1||sc->sc_video120_active||sc->sc_session124||
     sc->sc_worker133||sc->sc_pending131||sc->sc_video120_busy||sc->sc_pool145_busy)return EBUSY;
 if(sc->sc_diag149_sequence>=8)return ENOSPC;
 if(!sc->sc_queue147_count)return EAGAIN;
 if(sc->sc_pool145_count<1||sc->sc_pool145_count>4||sc->sc_queue147_head>=4||
     sc->sc_queue147_count>sc->sc_pool145_count||sc->sc_done149_head>=4||
     sc->sc_done149_count>=sc->sc_pool145_count||
     sc->sc_queue147_count+sc->sc_done149_count>sc->sc_pool145_count)return EIO;
 index=sc->sc_queue147[sc->sc_queue147_head];
 if(index>=sc->sc_pool145_count||!sc->sc_pool145[index]||
     !(sc->sc_queue147_mask&(1U<<index))||(sc->sc_done149_mask&(1U<<index)))return EIO;
 if(!(sc->sc_pool146_exposed&(1U<<index)))return EINVAL;
 seq=sc->sc_diag149_sequence+1;
 memset(sc->sc_pool145[index],0x80|seq,FTHD85_BYTES);
 sc->sc_queue147_mask&=~(1U<<index);sc->sc_queue147_count--;
 sc->sc_queue147_head=(sc->sc_queue147_head+1)%4;
 position=(sc->sc_done149_head+sc->sc_done149_count)%4;
 sc->sc_done149[position]=index;sc->sc_done149_count++;
 sc->sc_done149_seq[index]=seq;sc->sc_done149_mask|=1U<<index;sc->sc_diag149_sequence=seq;
 fthd_video150_notify(sc);

 return 0;
}
/* STAGE151: copy only a validated, POST-synced host snapshot. All entry
 * points hold BKL. No sleep/allocation/copyout and no pool pointer retention.
 * User mappings already exist, so sample record BEFORE copying camera bytes.
 * This is an admission policy, not revocation of previously delivered frames.
 * Never overwrite DONE/IDLE: no queued buffer means drop this observation.
 * 64 publications or128 source frames request the existing drain/STOP path.
 */
/* Process-context completion clock. Keep the same origin as user
 * CLOCK_MONOTONIC,not the boot-relative timeout clock116. No fabricated PTS. */
static int
fthd_stamp162(uint64_t *us)
{
 struct timespec t;int error;
 KERNEL_ASSERT_LOCKED();
 error=clock_gettime(curproc,CLOCK_MONOTONIC,&t);if(error)return error;
 if(t.tv_sec<0||t.tv_nsec<0||t.tv_nsec>=1000000000L||
     (uint64_t)t.tv_sec>(~0ULL-999999ULL)/1000000ULL)return EIO;
 *us=(uint64_t)t.tv_sec*1000000ULL+(uint64_t)t.tv_nsec/1000ULL;
 return *us?0:EIO;
}
static void
fthd_camera151(struct facetimehd_softc *sc)
{
 unsigned int index,position,seq;int enabled;uint64_t stamp;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_mmap151_mode)return;
 seq=sc->sc_live111->hdr[1];sc->sc_mmap151_source=seq;
#ifdef FTHD_ACTIVE56
 if(fthd_active56_paused(sc)){sc->sc_mmap151_skipped++;return;}
#endif

 if(!sc->sc_video119_open||sc->sc_pool145_busy||sc->sc_pool145_count<2||
     sc->sc_pool145_count>4||sc->sc_queue147_head>=4||sc->sc_done149_head>=4||
     sc->sc_queue147_count+sc->sc_done149_count>sc->sc_pool145_count)goto corrupt;
 if(sc->sc_stream152_stopping){sc->sc_stop118_requested=1;goto skip;}
 if((!sc->sc_stream152_started&&sc->sc_mmap151_published>=64)||!sc->sc_queue147_count)goto skip;
 index=sc->sc_queue147[sc->sc_queue147_head];
 if(index>=sc->sc_pool145_count||!sc->sc_pool145[index]||
     !(sc->sc_pool146_exposed&(1U<<index))||
     !(sc->sc_queue147_mask&(1U<<index))||(sc->sc_done149_mask&(1U<<index))||
     sc->sc_done149_count>=sc->sc_pool145_count)goto corrupt;
 enabled=video_record_enabled();
 if(enabled)memcpy(sc->sc_pool145[index],sc->sc_live111->pixels,fthd_frame_bytes(sc));
 else {memset(sc->sc_pool145[index],0,FTHD85_BYTES);sc->sc_mmap151_zeroed++;}
 if(fthd_stamp162(&stamp)||stamp<=sc->sc_last162_us)goto corrupt;
 sc->sc_done162_us[index]=stamp;sc->sc_last162_us=stamp;
 if(sc->sc_stream152_started) {
  uint64_t *trace=sc->sc_trace176;
  if(trace[1]<FTHD176_ROWS) {
   uint64_t *row=&trace[3+FTHD176_WORDS*trace[1]];
   row[0]=seq;row[1]=sc->sc_dma173_us;row[2]=stamp;row[3]=sc->sc_dma173_count;
   row[4]=sc->sc_submit174_ns;row[5]=sc->sc_first174_ns;
   row[6]=sc->sc_buffer174;row[7]=sc->sc_cookie174;
   row[8]=sc->sc_wait174_kind;row[9]=sc->sc_wait174_pending;
   row[10]=sc->sc_wait174_start;row[11]=sc->sc_wait174_irq;
   row[12]=sc->sc_wait174_end;
   row[13]=sc->sc_irq136_windows;row[14]=sc->sc_irq136_irqs;
   row[15]=sc->sc_irq136_ready;row[16]=sc->sc_irq136_timeouts;
   row[17]=sc->sc_service175_n;row[18]=sc->sc_service175_first;
   row[19]=sc->sc_busy175_n;row[20]=sc->sc_busy175_first;
   row[21]=sc->sc_busy175_last;row[22]=sc->sc_service175_last;
   row[23]=sc->sc_ready175_context;row[24]=sc->sc_slot175;
   row[25]=sc->sc_read175_max;row[26]=sc->sc_read175_max_end;
   row[27]=sc->sc_read175_max_end-sc->sc_read175_max;
   row[28]=sc->sc_busy175_context;row[29]=sc->sc_live111->hdr[6];
   row[30]=sc->sc_wait176_prepare;row[31]=sc->sc_wait176_sleep;
   row[32]=sc->sc_wait176_resume;row[33]=sc->sc_wait176_sleeps;
   row[34]=sc->sc_wait176_rc;
   row[35]=sc->sc_pause176_begin;row[36]=sc->sc_pause176_end;
   row[37]=sc->sc_pause176_kind;row[38]=sc->sc_pause176_n;
   row[39]=sc->sc_pause176_end-sc->sc_pause176_begin;
   memcpy(&row[40],sc->sc_wait179,sizeof(sc->sc_wait179));
   trace[1]++;
  } else trace[2]++;
 }
 sc->sc_queue147_mask&=~(1U<<index);sc->sc_queue147_count--;
 sc->sc_queue147_head=(sc->sc_queue147_head+1)%4;
 position=(sc->sc_done149_head+sc->sc_done149_count)%4;
 sc->sc_done149[position]=index;sc->sc_done149_count++;
 sc->sc_done149_seq[index]=seq;sc->sc_done149_mask|=1U<<index;
 sc->sc_mmap151_published++;
 fthd_video150_notify(sc);
 goto limit;
skip:
 sc->sc_mmap151_skipped++;
limit:
 if(!sc->sc_stream152_started&&(sc->sc_mmap151_published>=64||seq>=128))sc->sc_stop118_requested=1;
 return;
corrupt:
 sc->sc_mmap151_error=EIO;sc->sc_stop118_requested=1;
 fthd_video150_notify(sc);
 /* Preserve ownership/storage; do not guess which buffer is safe. */
}
static int
fthd_video148_dqbuf(void *v,struct v4l2_buffer *b,int (*record)(void))
{
 struct facetimehd_softc *sc=v;struct v4l2_buffer result;
 unsigned int index,seq;int error,enabled;uint64_t stamp;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(b->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE||b->memory!=V4L2_MEMORY_MMAP||
     !sc->sc_pool145_count)return EINVAL;
 if(sc->sc_pool145_busy||sc->sc_video120_busy||sc->sc_stream152_stopping)return EBUSY;
 if(!sc->sc_mmap151_mode && (sc->sc_worker133||sc->sc_pending131||
     (sc->sc_run110_state!=1&&sc->sc_run110_state!=4)))return EBUSY;
 if(sc->sc_mmap151_mode && (!sc->sc_video120_active||
     sc->sc_run110_state<2||sc->sc_run110_state>4))return EBUSY;
 if(record==NULL)return EINVAL;
 if(!sc->sc_done149_count)return EAGAIN;
 if(sc->sc_done149_head>=4||sc->sc_done149_count>sc->sc_pool145_count)return EIO;
 index=sc->sc_done149[sc->sc_done149_head];
 if(index>=sc->sc_pool145_count||index>=4||!sc->sc_pool145[index]||
     !(sc->sc_done149_mask&(1U<<index))||(sc->sc_queue147_mask&(1U<<index)))return EIO;
 seq=sc->sc_done149_seq[index];
 if(!seq||seq>(sc->sc_mmap151_mode?sc->sc_mmap151_source:sc->sc_diag149_sequence))return EIO;
 memset(&result,0,sizeof(result));result.type=V4L2_BUF_TYPE_VIDEO_CAPTURE;result.index=index;
 if((error=fthd_video145_querybuf(sc,&result))!=0)return error;
 /* No wait yet. With real completion,this policy sample must follow its wait.
  * It protects this return only:queued MMAP pages are already user-accessible. */
 enabled=!!record();
 if(!enabled)memset(sc->sc_pool145[index],0,FTHD85_BYTES);
 result.flags&=~(V4L2_BUF_FLAG_QUEUED|V4L2_BUF_FLAG_DONE);
 result.bytesused=fthd_frame_bytes(sc);result.sequence=seq;
 if(sc->sc_mmap151_mode){
  stamp=sc->sc_done162_us[index];if(!stamp||stamp>sc->sc_last162_us)return EIO;
  result.timestamp.tv_sec=stamp/1000000ULL;result.timestamp.tv_usec=stamp%1000000ULL;
  result.flags|=V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
 }
 sc->sc_done162_us[index]=0;
 sc->sc_done149_mask&=~(1U<<index);sc->sc_done149_seq[index]=0;
 sc->sc_done149_count--;sc->sc_done149_head=(sc->sc_done149_head+1)%4;
 fthd_video150_notify(sc);
 *b=result;
 return 0;
}

static int fthd_boundary123(struct facetimehd_softc *);
static int fthd_cpu54_auto(struct facetimehd_softc *);
static int fthd_cpu54_reclaim(struct facetimehd_softc *);
static int fthd_cold54_tail(struct facetimehd_softc *,unsigned int);
static int fthd_second54_wait(struct facetimehd_softc *);
static uint32_t fthd_cam4_pmcsr(const uint32_t *);

/* CAM54: audit the cold browser close boundary once. No restart or freeing.
 * FIRST words11..15: attempted,error,stage,parent_source,parent_DQ.
 */
static int
fthd_cold54_audit(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_first54_status,pci[64],pm;unsigned int i;
 uint64_t total;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(q[11])return EALREADY;
 q[11]=1;q[12]=EBUSY;q[13]=1;
 q[14]=sc->sc_queue112_produced;q[15]=sc->sc_dq153_completed;
 if(sc->sc_recover54_status[3]||sc->sc_recover54_status[9]||sc->sc_park54||
     sc->sc_pm54_status[2]||sc->sc_repeat54_status[2]||
     sc->sc_session124!=1||sc->sc_run110_state!=4||sc->sc_run110_error||
     sc->sc_video119_open||sc->sc_worker133||sc->sc_pending131||
     sc->sc_video120_busy||sc->sc_pool145_busy||sc->sc_dq153_busy||
     sc->sc_pool145_count||sc->sc_pool146_exposed||(sc->sc_pool146_retired_count != 2 && sc->sc_pool146_retired_count != 3) ||
     !fthd_pool145_retired_valid(sc, sc->sc_pool146_retired_count) ||
     sc->sc_mmap151_mode||sc->sc_stream152_started||sc->sc_stream152_stopping||
     sc->sc_queue147_count||sc->sc_queue147_mask||sc->sc_done149_count||sc->sc_done149_mask||
     !q[58]||q[59]||q[5]!=3||q[6]||
     (!q[15] && (!q[61] || q[61]>q[14] || !q[63] ||
       q[63]>sc->sc_pool146_retired_count || !sc->sc_mmap151_published ||
       sc->sc_mmap54_status[8]!=1 || sc->sc_mmap54_status[9] ||
       sc->sc_mmap54_status[10]!=1))||
     sc->sc_mmap151_zeroed||sc->sc_mmap151_error||sc->sc_mmap154_error||
     sc->sc_dq153_completed>sc->sc_mmap151_published||
     sc->sc_mmap151_published>sc->sc_mmap151_source||
     sc->sc_mmap151_source!=sc->sc_queue112_produced||
     sc->sc_stop107_completed!=7||!sc->sc_stop118_drained||
     !sc->sc_stop118_requested||!sc->sc_stop118_observed||
     !sc->sc_irq102_disable_ok||sc->sc_irq102_on||sc->sc_irq102_masked||
     !sc->sc_native54_status[5]||sc->sc_native54_status[4]||!sc->sc_native54_status[31]||
     !sc->sc_mapped||sc->sc_memsz<0xd130||!sc->sc_fw_mapped||
     sc->sc_fwsz<FTHD88_LIMIT||!sc->sc_isp_mapped||sc->sc_ispsz<0x41028||
     !sc->sc_dma86||!sc->sc_dma86_ready||!sc->sc_live111||!sc->sc_isp_started)goto out;
 for(i=0;i<4;i++)if(sc->sc_pool145[i])goto out;
 total=(uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1];
 if(
#ifdef FTHD_SHORT63
     !sc->sc_run110_initial || sc->sc_buf88_published[0]!=1 || sc->sc_buf88_published[1]!=1 ||
     sc->sc_buf88_returned[0]!=1 || sc->sc_buf88_returned[1]!=1 ||
     (uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_stop118_cutoff ||
#else
     !sc->sc_submit116[0]||!sc->sc_submit116[1]||
#endif
     sc->sc_submit116[0]!=sc->sc_done116[0]||sc->sc_submit116[1]!=sc->sc_done116[1]||
     total!=sc->sc_requeue108_returned||total+2!=sc->sc_queue112_produced)goto out;
 q[13]=2;error=ENXIO;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U||(pci[1]&0x406U)!=0x406U||pm==0xffffffffU||(pm&3))goto out;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])goto out;
 error=EIO;
 if(!fthd_irq102_fenced(sc,NULL)||pci_conf_read(sc->sc_pc,sc->sc_tag,0x94))goto out;
 if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=0x12||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bf||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd108)!=8||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd104)!=12||
     bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004)!=1||
     bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004))goto out;
 q[13]=3;error=fthd_boundary123(sc);if(!error)q[13]=4;
out:
 q[12]=(uint32_t)error;

 return error;
}

static int
fthd_video119_admit(void *v, int flags, int *size, uint8_t *buffer,
    void (*intr)(void *), void *arg)
{
 struct facetimehd_softc *sc=v;int error;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_REOPEN58
 if(sc->sc_active56_status[2]==6)return fthd_open58_admit(sc,size);
#endif

 if((error=fthd_auto55_open(sc))!=0)return error;

 if(sc->sc_cam30_attempted || sc->sc_cam29_active || sc->sc_cam8_fw_active || sc->sc_cam9_attempted)return EBUSY;
 if(!sc->sc_run110_registered)return ENXIO;
 if ((sc->sc_first54_status[2] || sc->sc_read_prefix) &&
     !(sc->sc_pm54_status[4] && !sc->sc_recover54_status[9] && sc->sc_recover54_status[3]) &&
     !(sc->sc_repeat54_status[4] && !sc->sc_repeat54_status[3] && !sc->sc_repeat54_status[52] &&
       sc->sc_recover54_status[9] && sc->sc_session124>=1 && sc->sc_session124<=2)) {
  if(sc->sc_recover54_status[9])return EALREADY;
  if(sc->sc_session124==1) {if(fthd_cold54_audit(sc)!=0)return EALREADY;}
  else {
   /* A read session puts no buffers on the MMAP history list. */
   if (sc->sc_read_mmap_parent != 0) {
    if (sc->sc_read_mmap_parent >= sc->sc_session124)
     return EBUSY;
   } else if ((error = fthd_cpu54_auto(sc)) != 0)
    return error;
   if((error=fthd_cold54_tail(sc,0))!=0)return error;
  }
 }
 if(sc->sc_dq153_busy || sc->sc_pool145_busy || sc->sc_video119_open || sc->sc_video120_busy || sc->sc_run110_state==2 || sc->sc_run110_state==3)return EBUSY;
 if(!buffer)return ENOMEM;
 if(sc->sc_recover54_status[7])return EBUSY;
 if(sc->sc_recover54_status[9]) {
  /* A restored but never-started open cannot be recycled. The one permitted
   * repeat must follow completed fresh native capture and its full STOP.
   */
  if(!sc->sc_native54_status[2])return EALREADY;
 } else if(sc->sc_recover54_status[3] &&
     (error=fthd_recover54_open(sc))!=0)return error;
 if(sc->sc_native54_status[2] && (error=fthd_reopen54_check(sc,1))!=0)return error;
 sc->sc_boundary123_probe=sc->sc_video120_active && sc->sc_run110_state==4;
 sc->sc_boundary123_reported=0;sc->sc_boundary123_error=0;
 sc->sc_video119_open=1;*size=fthd_frame_bytes(sc);
 return 0;
}
/* CAM54: metadata opens do not touch hardware, pool or session receipts.
 * Admission remains the old one-shot path, deferred until actual capture setup.
 * BKL serializes transitions; state2 rejects another preparing caller.
 */
static int
fthd_video119_open(void *v,int flags,int *size,uint8_t *buffer,
    void (*intr)(void *),void *arg)
{
 struct facetimehd_softc *sc=v;uint32_t *q=sc->sc_meta54_status;
 KERNEL_ASSERT_LOCKED();(void)intr;(void)arg;
#ifdef FTHD_ACTIVE56
#ifdef FTHD_REOPEN58
 if(sc->sc_closed58_phase!=CLOSED58_IDLE)return EBUSY;
 if(sc->sc_active56_status[2] && sc->sc_active56_status[2]!=6)return EBUSY;
#else
 if(sc->sc_active56_status[2])return EBUSY;
#endif
#endif

 if (sc->sc_auto55_pm != AUTO55_IDLE)return EBUSY;
 if(sc->sc_auto55_status[2]==1 || sc->sc_auto55_status[2]==2 || sc->sc_auto55_status[2]==5)return EBUSY;

 if(!sc->sc_run110_registered)return ENXIO;
 if(!buffer||!size)return ENOMEM;
 if(q[2]||sc->sc_video119_open||sc->sc_worker133||sc->sc_pending131||
     sc->sc_video120_busy||sc->sc_pool145_busy||sc->sc_dq153_busy||sc->sc_pool145_count||
     (sc->sc_run110_state!=1&&sc->sc_run110_state!=4)) {
  if(q[9]!=(unsigned int)-1)q[9]++;return EBUSY;
 }
 if(q[3]==(unsigned int)-1)return EOVERFLOW;
 sc->sc_capture_fps=30;sc->sc_capture_config=0;
 q[2]=1;q[3]++;q[11]=(uint32_t)flags;
 sc->sc_video119_open=1;*size=fthd_frame_bytes(sc);
 return 0;
}

static int
fthd_meta54_prepare(struct facetimehd_softc *sc,unsigned int reason)
{
 uint32_t saved[32],*q=sc->sc_meta54_status;uint8_t placeholder=0;int size=0,error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered)return ENXIO;
 if(q[2]==2){if(q[10]!=(unsigned int)-1)q[10]++;return EBUSY;}
 if(!sc->sc_video119_open)return ENXIO;
 /* State0 is only the pre-existing internal already-admitted path. */
 if(!q[2])return 0;
 if(q[2]==3) {
  /* A positive REQBUFS after retiring a stopped pool starts a new
   * capture session on the same file. Run the cold admission checks
   * while the released pool is still empty. */
  const uint32_t *m = sc->sc_mmap54_status;
  if (reason != 1 || !sc->sc_native54_status[2] ||
      sc->sc_pool145_count || sc->sc_pool145_busy || sc->sc_pool146_exposed ||
      sc->sc_video120_busy || sc->sc_dq153_busy ||
      sc->sc_active56_status[2] || sc->sc_auto55_status[2] ||
      sc->sc_recover54_status[3] || sc->sc_recover54_status[9] ||
      sc->sc_run110_state != 4 || sc->sc_run110_error ||
      sc->sc_worker133 || sc->sc_pending131 || sc->sc_mmap151_mode ||
      sc->sc_stream152_started || sc->sc_stream152_stopping ||
      sc->sc_stop107_completed != 7 || !sc->sc_stop118_drained ||
      m[2] != 1 || m[3] || m[8] != 1 || m[9] || m[10] != 1)
   return 0;
  /* Four retired buffers require a reclaim. A live mapping may go
   * away between requests. Leave META54 admitted for that retry.
   * The reclaim path still obtains its own exclusive VM claim. */
  if ((sc->sc_pool146_retired_count == 4 ||
      (sc->sc_session124 == 2 && sc->sc_pool145_triple_reclaimed &&
      sc->sc_pool146_retired_count == 3)) && sc->sc_session124 >= 2 &&
      sc->sc_session124 < FTHD131_SESSIONS && !((sc->sc_session124 - sc->sc_read_epochs) & 1U) &&
      sc->sc_video119_child != NULL) {
   uint32_t vm[8];

   udv_video157_status(sc->sc_video119_child->dv_unit, vm);
   if (vm[0] == 1 && vm[2] && !vm[3] && vm[4] && !vm[5] &&
       !vm[6] && vm[7] != 0xffffffffU)
    return EBUSY;
  }
 } else {
  if(q[2]==4)return q[7]?(int)q[7]:EIO;
  if(q[2]!=1||reason<1||reason>2)return EINVAL;
 }
 if(q[5]==(unsigned int)-1)return EOVERFLOW;
 q[2]=2;q[5]++;q[12]=reason;q[7]=EIO;
 memcpy(saved,q,sizeof(saved));
 sc->sc_video119_open=0;
 error=fthd_video119_admit(sc,(int)q[11],&size,&placeholder,NULL,NULL);
 /* Guarded restore copies the pristine softc; preserve metadata receipt. */
 memcpy(q,saved,sizeof(saved));
 q[7]=(uint32_t)error;q[2]=error?4:3;
#ifdef FTHD_SHORT63
 /* Latch the lease at the actual failure, not at a later observer sample.
  * No retry or mutation of the lease; words22..31 are reserved ABI1 fields. */
 if(error) {
  q[15]=q[5];q[22]=sc->sc_submit116[0];q[23]=sc->sc_submit116[1];
  memset(&q[24],0,8*sizeof(*q));
  if(sc->sc_video119_child)udv_video157_status(sc->sc_video119_child->dv_unit,&q[24]);
 }
#endif
 if(!error)q[6]++;
 else sc->sc_video119_open=1; /* descriptor remains open until final close */

 return error;
}

static int
fthd_meta54_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[32];
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 memcpy(q,sc->sc_meta54_status,sizeof(q));q[0]=0x434f3534U;q[1]=1;
 q[16]=sc->sc_video119_open;q[17]=sc->sc_pool145_count;q[18]=sc->sc_worker133;
 q[19]=sc->sc_pending131;q[20]=sc->sc_session124;q[21]=sc->sc_dq153_generation;
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}

/*
 * read(2) has already delivered a frame. The worker owns the remaining
 * completions and the STOP sequence. Keep the metadata admission until
 * its terminal wakeup so a new client cannot inherit a half-stopped ISP.
 */
static int
fthd_read_drain(struct facetimehd_softc *sc)
{
 uint64_t deadline, now;
 int error;

 KERNEL_ASSERT_LOCKED();
 deadline = fthd_clock116() + 5000000000ULL;
 while (sc->sc_worker133 || sc->sc_run110_state == 3) {
  now = fthd_clock116();
  if (now >= deadline)
   return ETIMEDOUT;
  error = tsleep_nsec(sc, PWAIT, "fthdrdcl", deadline - now);
  if (error && error != EWOULDBLOCK)
   return error;
 }
 if (sc->sc_run110_error)
  return sc->sc_run110_error;
 if (sc->sc_run110_state != 4 || sc->sc_pending131 ||
     sc->sc_stop107_completed != 7 || !sc->sc_stop118_observed ||
     !sc->sc_stop118_drained || !sc->sc_irq102_disable_ok ||
     sc->sc_submit116[0] != sc->sc_done116[0] ||
     sc->sc_submit116[1] != sc->sc_done116[1] ||
     (uint64_t)sc->sc_submit116[0] + sc->sc_submit116[1] !=
     sc->sc_requeue108_returned)
  return EIO;
 return 0;
}

static int
fthd_video119_close_lat70_impl(void *v)
{
 struct facetimehd_softc *sc=v;uint32_t *q=sc->sc_meta54_status;
 int drain_error = 0, wait_read;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_ACTIVE56
 if(sc->sc_active56_status[2]
#ifdef FTHD_REOPEN58
     && (sc->sc_active56_status[2]!=6 || q[2]==3)
#endif
     ) {
  int e=fthd_active56_stop(sc);
  if(e)fthd_active56_fail(sc,e);
 }
#endif

 if(q[2]==2)return EBUSY;
 if(q[2]==1||q[2]==4) {
  if(q[2]==1){if(q[4]!=(unsigned int)-1)q[4]++;}
  else if(q[14]!=(unsigned int)-1)q[14]++;
#ifdef FTHD_IO59
  fthd_io59_closed(sc);
#endif
  q[2]=0;sc->sc_video119_open=0;return 0;
 }
 wait_read = q[2] == 3 && q[12] == 2 && sc->sc_video120_active &&
     sc->sc_video120_delivered && !sc->sc_video120_busy &&
     !sc->sc_pool145_count && !sc->sc_mmap151_mode &&
     !sc->sc_stream152_started && !sc->sc_stream152_stopping &&
     !sc->sc_active56_status[2] && !sc->sc_pending131 &&
     sc->sc_worker133 && sc->sc_run110_state == 3;
 /* A first native MMAP session can still have hardware completions
  * in flight. Keep MMAP accounting active until STREAMOFF drains them. */
 if (sc->sc_session124 == 1 && sc->sc_mmap151_mode &&
     sc->sc_stream152_started && !sc->sc_active56_status[2]) {
  drain_error = fthd_video152_streamoff(sc, V4L2_BUF_TYPE_VIDEO_CAPTURE);
  if (drain_error)
   printf("%s: capture drain failed: error %d\n", sc->sc_dev.dv_xname, drain_error);
 }
 if((sc->sc_pending131 || sc->sc_session124>=2) && (sc->sc_run110_state==2 || sc->sc_run110_state==3))sc->sc_cancel124=1;
 if(sc->sc_video120_active && (sc->sc_run110_state==2 || sc->sc_run110_state==3) && !sc->sc_stop107_attempted) {
  sc->sc_stop118_requested=1;
 }
 fthd_video145_release(sc);
#ifdef FTHD_REOPEN58
 fthd_open58_close(sc);
#endif

#ifdef FTHD_IO59
 fthd_io59_closed(sc);
#endif
 if(q[8]!=(unsigned int)-1)q[8]++;
 sc->sc_video119_open=0;
 wakeup(sc);
 if (wait_read) {
  drain_error = fthd_read_drain(sc);
  if (drain_error)
   printf("%s: read drain failed: error %d\n",
       sc->sc_dev.dv_xname, drain_error);
 }
 q[2]=0;
 return drain_error;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_video119_close(void *v)
{
 uint64_t seq=fthd_lat70_transition((struct facetimehd_softc *)v,5);
 int error=fthd_video119_close_lat70_impl(v);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}
static int
fthd_video119_querycap(void *v, struct v4l2_capability *c)
{
 struct facetimehd_softc *sc=v;
 memset(c,0,sizeof(*c));
 strlcpy(c->driver,"facetimehd",sizeof(c->driver));
 strlcpy(c->card,"FaceTime HD BCM1570",sizeof(c->card));
 strlcpy(c->bus_info,sc->sc_dev.dv_xname,sizeof(c->bus_info));
 c->version=154;
 /* Native read plus the validated MMAP STREAMON/STREAMOFF path. */
 c->device_caps=V4L2_CAP_VIDEO_CAPTURE|V4L2_CAP_READWRITE|V4L2_CAP_STREAMING;
 c->capabilities=c->device_caps|V4L2_CAP_DEVICE_CAPS;
 return 0;
}
static int
fthd_video119_enum_fmt(void *v, struct v4l2_fmtdesc *f)
{
 if(f->index || f->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE)return EINVAL;
 memset(f,0,sizeof(*f));f->type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
 f->pixelformat=V4L2_PIX_FMT_YUYV;
 strlcpy(f->description,"YUYV 4:2:2",sizeof(f->description));return 0;
}
static int
fthd_video119_fsizes(void *v, struct v4l2_frmsizeenum *f)
{
	unsigned int index = f->index;
	if (index >= nitems(fthd_profiles) || f->pixel_format != V4L2_PIX_FMT_YUYV)
		return EINVAL;
	memset(f, 0, sizeof(*f));
	f->index = index;
	f->pixel_format = V4L2_PIX_FMT_YUYV;
	f->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	f->discrete.width = fthd_profiles[index].width;
	f->discrete.height = fthd_profiles[index].height;
	return 0;
}
static unsigned int
fthd_choose_config(uint32_t width, uint32_t height)
{
	/* Keep the original default for a zero or unspecified dimension. */
	if (!width || !height)
		return 0;
	uint64_t d0 = (uint64_t)(width > 1280 ? width-1280 : 1280-width) +
	    (height > 720 ? height-720 : 720-height);
	uint64_t d1 = (uint64_t)(width > 640 ? width-640 : 640-width) +
	    (height > 360 ? height-360 : 360-height);
	return d1 < d0;
}
static int
fthd_video119_fivals(void *v, struct v4l2_frmivalenum *f)
{
	uint32_t index = f->index;
	const struct fthd_profile *p = &fthd_profiles[fthd_choose_config(f->width, f->height)];
	if (index > 1 || f->pixel_format != V4L2_PIX_FMT_YUYV ||
	    f->width != p->width || f->height != p->height)
		return EINVAL;
	memset(f, 0, sizeof(*f));
	f->pixel_format = V4L2_PIX_FMT_YUYV;
	f->width = p->width; f->height = p->height;
	f->type = V4L2_FRMIVAL_TYPE_DISCRETE; f->index = index;
	f->discrete.numerator = 1; f->discrete.denominator = index ? 25 : 30;
	return 0;
}
static int
fthd_fmt_fill(struct v4l2_format *f, unsigned int config)
{
	const struct fthd_profile *p = &fthd_profiles[config];
	if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return EINVAL;
	memset(f, 0, sizeof(*f));
	f->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	f->fmt.pix.width = p->width; f->fmt.pix.height = p->height;
	f->fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
	f->fmt.pix.field = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = 2 * p->width;
	f->fmt.pix.sizeimage = f->fmt.pix.bytesperline * p->height;
	f->fmt.pix.colorspace = V4L2_COLORSPACE_SRGB;
	return 0;
}
static int
fthd_fmt_get(void *v, struct v4l2_format *f)
{
	return fthd_fmt_fill(f, fthd_config(v));
}
static int
fthd_fmt_try(void *v, struct v4l2_format *f)
{
	return fthd_fmt_fill(f, fthd_choose_config(f->fmt.pix.width, f->fmt.pix.height));
}
static int
fthd_fmt_set(void *v, struct v4l2_format *f)
{
	struct facetimehd_softc *sc = v;
	unsigned int config = fthd_choose_config(f->fmt.pix.width, f->fmt.pix.height);
	KERNEL_ASSERT_LOCKED();
	if (f->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return EINVAL;
	if (config != fthd_config(sc)) {
		if (!sc->sc_video119_open || sc->sc_pool145_count || sc->sc_pool145_busy ||
		    sc->sc_video120_busy || sc->sc_dq153_busy || sc->sc_worker133 ||
		    sc->sc_pending131 || sc->sc_stream152_started || sc->sc_stream152_stopping ||
		    sc->sc_mmap151_mode || sc->sc_meta54_status[2] == 2 ||
		    (sc->sc_run110_state != 1 && sc->sc_run110_state != 4))
			return EBUSY;
		sc->sc_capture_config = config;
	}
	return fthd_fmt_fill(f, config);
}
static int
fthd_video119_parm(void *v, struct v4l2_streamparm *p)
{
 if(p->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE)return EINVAL;
 memset(p,0,sizeof(*p));p->type=V4L2_BUF_TYPE_VIDEO_CAPTURE;
 p->parm.capture.capability=V4L2_CAP_TIMEPERFRAME;
 p->parm.capture.timeperframe.numerator=1;
 p->parm.capture.timeperframe.denominator=fthd_capture_fps(v);return 0;
}

static int
fthd_video119_setparm(void *v, struct v4l2_streamparm *p)
{
 struct facetimehd_softc *sc = v;
 uint32_t n = p->parm.capture.timeperframe.numerator;
 uint32_t d = p->parm.capture.timeperframe.denominator;
 unsigned int fps = 30;

 KERNEL_ASSERT_LOCKED();
 if (p->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
  return EINVAL;
 /* Choose the nearest available frame interval. A zero requests default. */
 if (n && d && (uint64_t)n * 300 > (uint64_t)d * 11)
  fps = 25;
 if (fps != fthd_capture_fps(sc)) {
  if (!sc->sc_video119_open || sc->sc_meta54_status[2] != 1 ||
      sc->sc_worker133 || sc->sc_pending131 || sc->sc_pool145_count)
   return EBUSY;
  sc->sc_capture_fps = fps;
 }
 return fthd_video119_parm(sc, p);
}
static int
fthd_video119_enum_input(void *v, struct v4l2_input *i)
{
 if(i->index)return EINVAL;
 memset(i,0,sizeof(*i));i->type=V4L2_INPUT_TYPE_CAMERA;
 strlcpy(i->name,"FaceTime HD",sizeof(i->name));return 0;
}
static int fthd_video119_s_input(void *v,int i){return i?EINVAL:0;}
static int fthd_video119_g_input(void *v,int *i){*i=0;return 0;}
static int fthd_video119_bufsize(void *v){return 1843200;}
/* BKL producer -> MI mutex only. Filters never acquire BKL or call us. */
static void
fthd_notify121(struct facetimehd_softc *sc)
{
 int terminal,error;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_ACTIVE56
 if(fthd_active56_paused(sc)){fthd_video150_notify(sc);return;}
#endif

 fthd_video150_notify(sc);
 if(!sc->sc_video120_active || !sc->sc_video119_open || !sc->sc_video119_child)return;
 terminal=sc->sc_run110_state==4 || sc->sc_run110_state==5;
 error=sc->sc_run110_state==5?(sc->sc_run110_error?sc->sc_run110_error:EIO):0;
 video_read_ready(sc->sc_video119_child,(size_t)(sc->sc_hide124_tail?0:sc->sc_queue112_count)*fthd_frame_bytes(sc),terminal,error);
}
/* STAGE123: read-only post-close boundary audit. This is not a restart
 * or proof that every device engine is quiescent. Never ACK, sync, zero,
 * reset indexes, release DMA, or re-enter the first-session worker here.
 * Caller holds BKL; M_NOWAIT scratch is private and never device-visible.
 */
static int
fthd_boundary123_lat64_impl(struct facetimehd_softc *sc)
{
 static const uint32_t offsets[7]={0x800700,0x808700,0x808900,0x808b00,0x809b00,0x80ab00,0x80ad00};
 static const uint32_t sizes[7]={512,8,8,64,64,8,8};
 static const uint32_t types[7]={2,0,0,0,1,1,1},sources[7]={0,1,1,2,3,3,2};
 uint32_t *words=NULL,w[3],v,expected,en,cfg94;
 pcireg_t cmd=0;
 uint64_t total;
 unsigned int c,i,j,n=0,base=0,waiting[7]={0},changed=0;
 int queued=sc->sc_run110_state==2 && sc->sc_session124>=1 &&
     sc->sc_session124<FTHD131_SESSIONS && sc->sc_pending131==sc->sc_session124+1;
 int second=sc->sc_session124>=2 && sc->sc_session124<=FTHD131_SESSIONS &&
     sc->sc_restart124_attempted && (sc->sc_run110_state==4 || queued);

 int error=EIO;
 KERNEL_ASSERT_LOCKED();
 if((sc->sc_run110_state!=4 && !queued) ||
     (sc->sc_session124>1 && sc->sc_restart124_attempted && !second) || sc->sc_run110_error || !sc->sc_stream122 ||
     !sc->sc_video120_active ||
     !sc->sc_run110_initial || !sc->sc_capture88_attempted ||
     !sc->sc_start88_completed || !sc->sc_requeue108_attempted ||
     !sc->sc_stop118_requested || !sc->sc_stop118_observed ||
     !sc->sc_stop118_drained || !sc->sc_stop107_attempted ||
     sc->sc_stop107_completed!=7 || !sc->sc_irq102_disable_ok ||
     sc->sc_irq102_on || sc->sc_irq102_masked)goto out;

 if(!sc->sc_mapped || sc->sc_memsz<0xd000 || !sc->sc_fw_mapped ||
     sc->sc_fwsz<FTHD88_LIMIT || !sc->sc_isp_mapped ||
     sc->sc_ispsz<0x41028 || !sc->sc_isp_started ||
     !sc->sc_channels_valid || sc->sc_num_channels!=7 ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_s2_map87_done ||
     !sc->sc_dma87_synced || !sc->sc_queue112_ready || !sc->sc_live111)goto out;
 total=(uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1];

 if(total!=sc->sc_stop118_cutoff || total!=sc->sc_requeue108_returned ||
     sc->sc_done116[0]!=sc->sc_submit116[0] ||
     sc->sc_done116[1]!=sc->sc_submit116[1] ||
     !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
     total+2!=sc->sc_queue112_produced ||
     total+2!=sc->sc_live111->hdr[1] || sc->sc_queue112_count>8 ||
     sc->sc_queue112_head>=8 ||
     (uint64_t)sc->sc_queue112_acked+sc->sc_queue112_dropped+
     sc->sc_queue112_count!=sc->sc_queue112_produced)goto out;
 for(i=0;i<8;i++)if(!sc->sc_queue112[i])goto out;
 for(i=0;i<2;i++) {
  struct fthd_dma85_buf *b=&sc->sc_dma86->buf[i];

  if(!b->created || !b->allocated || !b->mapped || !b->loaded ||
      !b->map || !b->kva || b->map->dm_nsegs<1 ||
      b->map->dm_nsegs>FTHD85_PAGES ||
      sc->sc_dma86->first_index[i]!=sc->sc_cam26_base+i*450 ||
      sc->sc_dma86->pte_offset[i]!=0x9000+sc->sc_cam26_base*4+i*1800 ||
      sc->sc_dma86->isp_address[i]!=0xc0000000U+sc->sc_cam26_base*4096+i*FTHD85_BYTES)goto out;
  total=0;
  for(j=0;j<(unsigned int)b->map->dm_nsegs;j++) {
   bus_addr_t addr=b->map->dm_segs[j].ds_addr;
   bus_size_t len=b->map->dm_segs[j].ds_len,off;
   if((addr&4095) || !len || (len&4095) || len>FTHD85_BYTES-total ||
       (uint64_t)addr>0xfffffffffffULL ||
       (uint64_t)(len-1)>0xfffffffffffULL-(uint64_t)addr)goto out;
   for(off=0;off<len;off+=4096) {
    if(n>=900 || sc->sc_dma86->pages[n]!=(uint32_t)((addr+off)>>12))goto out;
    for(unsigned int k=0;k<n;k++)
     if(sc->sc_dma86->pages[k]==sc->sc_dma86->pages[n])goto out;
    n++;
   }
   total+=len;
  }
  if(total!=FTHD85_BYTES || n!=(i+1)*450)goto out;
 }

 for(c=0;c<7;c++) {
  struct fthd_channel39 *ch=&sc->sc_channels[c];
  if((c==1 && ch->index!=(second?(2U+37U*(sc->sc_session124-1U))%8U:2U)) || (c==3 && ch->index!=((second?sc->sc_h2tstart129:0U)+2+sc->sc_stop118_cutoff)%64) ||
      ch->offset!=offsets[c] || ch->size!=sizes[c] ||
      ch->type!=types[c] || ch->source!=sources[c] || ch->index>=sizes[c])goto out;
 }

 en=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 cfg94=pci_conf_read(sc->sc_pc,sc->sc_tag,0x94);
 (void)bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

 if(en || cfg94 || !fthd_irq102_fenced(sc,&cmd) || (cmd&6)!=6)goto out;

 bus_space_barrier(sc->sc_memt,sc->sc_memh,0x9000,0x4000,BUS_SPACE_BARRIER_READ);
 for(i=0;i<4096;i++) {
  expected=fthd_cam26_pte(sc->sc_dma86,i);
  v=bus_space_read_4(sc->sc_memt,sc->sc_memh,0x9000+i*4);
  if(v!=expected) {
   goto out;
  }
 }

 words=malloc(2016*sizeof(*words),M_DEVBUF,M_NOWAIT);
 if(!words){error=ENOMEM;goto out;}
 /* Snapshot every ring's first12 descriptor bytes, then compare word for word.
  * Firmware is autonomous; two equal reads still do not establish quiescence. */
 for(c=0;c<7;c++) {
  struct fthd_channel39 *ch=&sc->sc_channels[c];
  for(i=0;i<ch->size;i++) {
   for(j=0;j<3;j++)w[j]=fthd_read88(sc,ch->offset+i*64+j*4);
   if(!(w[0]&1))waiting[c]++;
   memcpy(words+base,w,sizeof(w));base+=3;

   if(c==3 && w[0]!=sc->sc_slot116[i]) {
    goto out;
   }
  }
 }
 base=0;
 for(c=0;c<7;c++) {
  struct fthd_channel39 *ch=&sc->sc_channels[c];
  for(i=0;i<ch->size;i++)for(j=0;j<3;j++) {
   v=fthd_read88(sc,ch->offset+i*64+j*4);
   if(v!=words[base++])changed++;
  }
 }

 if(changed){goto out;}

 for(c=0;c<7;c++)if(waiting[c])goto out;
 /* Recheck the hardware fence after the bounded read-only scan. */

 if(bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004) ||
     pci_conf_read(sc->sc_pc,sc->sc_tag,0x94) || !fthd_irq102_fenced(sc,&cmd) || (cmd&6)!=6)goto out;
 error=0;

out:
 if(words)free(words,M_DEVBUF,2016*sizeof(*words));

 return error;
}

static int
fthd_boundary123(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,1,0,0);
 int error=fthd_boundary123_lat64_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

/* STAGE126: second native session, independent requeue until close, then STOP.
 * Firmware, S2 PTEs, DMA maps, SHM records and ring indexes are retained.
 * Frame descriptors and the8-page IO pool are reserved once. Never retry an error.
 */
/* STAGE128: eight reserved pages, one per IO ring slot. A page is eligible
 * only after validated completion and copying any requested result to the host.
 * Any error after acquisition leaves active=1 and prevents all further reuse.
 * No reset/free/rollback on a failed command. All callers hold BKL.
 */
static int
fthd_cmd124_lat64_impl(struct facetimehd_softc *sc,uint32_t slots[8][3],
    const uint32_t *tx,unsigned int bytes,unsigned int response,uint32_t *result)
{
 struct fthd_channel39 *ch=&sc->sc_channels[1];
 uint32_t base,entry,w[3],op=tx[1];
 unsigned int i,index=ch->index,reuse;
 KERNEL_ASSERT_LOCKED();
 if((sc->sc_session124<2 || sc->sc_session124>FTHD131_SESSIONS) || !sc->sc_irq102_on || index>=8 ||
     sc->sc_cmd128_active || !sc->sc_cmd128_base ||
     bytes<8 || bytes>104 || (bytes&3) || response>104 ||
     (result && (op!=0x106 || bytes!=104 || response!=104)) ||
     ((sc->sc_cancel124 || !sc->sc_video119_open) &&
      !(sc->sc_stop107_attempted && sc->sc_stop118_drained &&
        sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1] &&
        sc->sc_stop107_completed<7 && op==((const uint32_t[]){
          0x101,0x104,0xd01,0xd04,0xc114,0xc103,0xc101})[sc->sc_stop107_completed])))return EIO;
 sc->sc_cmd128_active=1;
 if(fthd_service88(sc))return EIO;
 entry=ch->offset+index*64;base=sc->sc_cmd128_base+index*4096;
 if(sc->sc_cmd128_base<FTHD88_ARENA || (sc->sc_cmd128_base&4095) ||
     (uint64_t)sc->sc_desc124[1]+4096!=sc->sc_cmd128_base ||
     (uint64_t)sc->sc_cmd128_base+0x8000>sc->sc_shm88_next ||
     (uint64_t)sc->sc_cmd128_base+0x8000>fthd_limit125(sc) ||
     (uint64_t)sc->sc_cmd128_base+0x8000>sc->sc_fwsz ||
     !fthd_same88(sc,entry,slots[index]) || !(slots[index][0]&1))return EIO;
 reuse=sc->sc_cmd128_state[index]==2;
 if(sc->sc_cmd128_state[index]!=0 && !reuse)return EIO;
 if(reuse) {
  if(slots[index][0]!=(base|1U) || fthd_read88(sc,base) ||
      fthd_read88(sc,base+4)!=sc->sc_cmd128_op[index])return EIO;
 } else if((slots[index][0]&~1U)>=sc->sc_cmd128_base)return EIO;
 sc->sc_cmd128_state[index]=1;
 for(i=0;i<26;i++)fthd_write88(sc,base+i*4,i<bytes/4?tx[i]:0);
 for(i=0;i<26;i++)if(fthd_read88(sc,base+i*4)!=(i<bytes/4?tx[i]:0))return EIO;
 if(!fthd_same88(sc,entry,slots[index]))return EIO;

 fthd_write88(sc,entry+4,bytes);fthd_write88(sc,entry+8,response);
 if(op==0x100)sc->sc_start88_published=1;
 sc->sc_cmd128_published++;if(reuse)sc->sc_cmd128_reuses++;
 fthd_write88(sc,entry,base);ch->index=(index+1)%8;fthd_door88(sc,1);
 if(fthd_wait88(sc,entry,base))return EIO;
 for(i=0;i<3;i++)w[i]=fthd_read88(sc,entry+i*4);
 if(w[0]!=(base|1U) || w[1]>bytes || w[2]>response ||
     fthd_read88(sc,base) || fthd_read88(sc,base+4)!=op ||
     !fthd_same88(sc,entry,w))return EIO;
 if(result) {
  for(i=0;i<26;i++)result[i]=fthd_read88(sc,base+i*4);
  for(i=0;i<26;i++)if(result[i]!=fthd_read88(sc,base+i*4))return EIO;
  if(result[0] || result[1]!=op || !fthd_same88(sc,entry,w))return EIO;
 }
 for(i=0;i<3;i++)slots[index][i]=w[i];
 sc->sc_cmd128_op[index]=op;sc->sc_cmd128_state[index]=2;
 sc->sc_cmd128_completed++;sc->sc_cmd128_active=0;

 return 0;
}

static int
fthd_cmd124(struct facetimehd_softc *sc,uint32_t slots[8][3],
    const uint32_t *tx,unsigned int bytes,unsigned int response,uint32_t *result)
{
 uint64_t seq=fthd_lat64_begin(sc,7,tx[1],bytes);
 int error=fthd_cmd124_lat64_impl(sc,slots,tx,bytes,response,result);
 fthd_lat64_end(seq,error);return error;
}

/* Both tokens are zero once their measured phase has ended. */
static int
fthd_lat70_finish(uint64_t start,uint64_t stop,int error)
{
 if(start)fthd_lat64_end(start,error);
 if(stop)fthd_lat64_end(stop,error);
 return error;
}

static int
fthd_restart124_lat64_impl(struct facetimehd_softc *sc)
{
 const struct {uint32_t opcode,bytes,value;} pipeline[]={
  {0x107,16,0},{0x801,28,0},{0xb01,40,0},{0x10e,16,1},
  {0x10f,16,0},{0x8206,16,3},{0xc00,12,0},{0xc300,12,0},
  {0x218,16,60},{0x21a,16,75},{0x229,16,8},{0x115,16,0x101},
  {0x124,16,0x10002},{0xd05,12,0},{0xd00,12,0},
  {0x208,16,fthd_capture_fps(sc)*256U},{0x20a,16,FTHD_AE_MIN_FPS*256U},
  {0xc100,12,0},{0xc102,12,0},{0xc113,12,0},{0x8106,16,0}
 };
 static const uint32_t ctrl[6]={0xb02,0xb03,0xb04,0xb05,0x300,0x20a};
 const uint32_t vals[6]={128,128,128,128,0,FTHD_AE_MIN_FPS*256U};
 static const uint32_t stop[7]={0x101,0x104,0xd01,0xd04,0xc114,0xc103,0xc101};
 uint32_t slots[8][3],tx[96],base,entry,old[3],camera[26],config_size;
 unsigned int i,j,first_h2t=sc->sc_channels[3].index;
 uint64_t wait_start,lat70_start=0,lat70_stop=0;
 KERNEL_ASSERT_LOCKED();
 lat70_start=fthd_lat64_begin(sc,201,0,0);
 if((sc->sc_session124<2 || sc->sc_session124>FTHD131_SESSIONS) || sc->sc_fwsz<fthd_limit125(sc) || sc->sc_restart124_attempted ||
     sc->sc_cancel124 || !sc->sc_video119_open)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 sc->sc_restart124_attempted=1;sc->sc_h2tstart129=first_h2t;
 if(sc->sc_shm88_count>8 || sc->sc_shm88_next<FTHD88_ARENA || sc->sc_shm88_next>fthd_limit125(sc))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 for(i=0;i<7+sc->sc_shm88_count;i++) {
  struct fthd_shm_record43 *r=i<4?&sc->sc_shm_records[i]:i==4?&sc->sc_shm75e:i==5?&sc->sc_shm79f:i==6?&sc->sc_shm80g:&sc->sc_shm88[i-7];
  if(r->published && (r->end<=r->payload || r->end>sc->sc_shm88_next))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 }
 for(i=0;i<8;i++) {
  entry=sc->sc_channels[1].offset+i*64;
  for(j=0;j<3;j++)slots[i][j]=fthd_read88(sc,entry+j*4);
  if(!(slots[i][0]&1) || (slots[i][0]&~1U)<0x800000 ||
      (slots[i][0]&~1U)>=sc->sc_shm88_next || (slots[i][0]&2) ||
      slots[i][1]>104 || slots[i][2]>104 ||
      (uint64_t)(slots[i][0]&~1U)+104>sc->sc_shm88_next)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 }
 if(sc->sc_session124==2) {
  base=(sc->sc_shm88_next+4095U)&~4095U;
  if(base<FTHD88_ARENA || (uint64_t)base+0xa000>fthd_limit125(sc) || (uint64_t)base+0xa000>sc->sc_fwsz)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  sc->sc_desc124[0]=base;sc->sc_desc124[1]=base+4096;
  sc->sc_cmd128_base=base+8192;
  sc->sc_shm88_next=base+0xa000;
 } else {
  /* Worker revalidated AUDIT131 before selecting the next epoch. Keep the owned
   * descriptor and IO pages; only per-session counters and reuse budget reset. */
  if(sc->sc_pending131 || sc->sc_cmd128_active ||
      sc->sc_cmd128_published!=37 || sc->sc_cmd128_completed!=37 ||
      sc->sc_cmd128_reuses!=(sc->sc_session124==3?29U:37U) || sc->sc_freed88!=0x70 ||
      sc->sc_reused127!=0x70 || sc->sc_shm88_count ||
      (uint64_t)sc->sc_desc124[0]+4096!=sc->sc_desc124[1] ||
      (uint64_t)sc->sc_desc124[1]+4096!=sc->sc_cmd128_base ||
      (uint64_t)sc->sc_cmd128_base+0x8000!=sc->sc_shm88_next)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  for(i=0;i<8;i++)if(sc->sc_cmd128_state[i]!=2 ||
      slots[i][0]!=(sc->sc_cmd128_base+i*4096+1U))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  sc->sc_cmd128_published=sc->sc_cmd128_completed=sc->sc_cmd128_reuses=0;
  sc->sc_reused127=0; /* FREE bits remain until each matching request is served. */
 }
 /* No old user read may survive the successful reopened open. Host-only
  * snapshots are reused; old queued tail is intentionally a prior session. */
 sc->sc_queue112_head=sc->sc_queue112_count=0;sc->sc_hide124_tail=0;
 sc->sc_queue112_produced=sc->sc_queue112_acked=sc->sc_queue112_dropped=0;
 sc->sc_video120_delivered=0;
 memset(sc->sc_live111->hdr,0,sizeof(sc->sc_live111->hdr));
 sc->sc_live111->hdr[0]=1;sc->sc_live111->hdr[2]=fthd_frame_bytes(sc);
 sc->sc_live111->hdr[3]=fthd_profile(sc)->width;sc->sc_live111->hdr[4]=fthd_profile(sc)->height;
 sc->sc_live111->hdr[5]=0x56595559;
 memset(sc->sc_time113,0,sizeof(sc->sc_time113));sc->sc_time113[0]=2;
 memset(sc->sc_trace114,0,sizeof(sc->sc_trace114));sc->sc_trace114[0]=4;
 sc->sc_run110_initial=0;
 sc->sc_stop118_requested=sc->sc_stop118_observed=sc->sc_stop118_cutoff=0;
 sc->sc_stop118_returns=sc->sc_stop118_drained=0;
 sc->sc_stop107_attempted=sc->sc_stop107_completed=0;
 sc->sc_single116=sc->sc_requeue108_attempted=sc->sc_requeue108_active=0;
 sc->sc_requeue108_returned=0;
 sc->sc_series109_round=sc->sc_series109_h2t_wraps=sc->sc_series109_t2h_wraps=0;
 sc->sc_service88_count=0; /* New bounded bring-up budget; retain SHM records. */
 sc->sc_start88_published=sc->sc_start88_completed=0;
 for(i=0;i<2;i++) {
  sc->sc_buf88_published[i]=sc->sc_buf88_returned[i]=sc->sc_buf88_nonzero[i]=0;
  sc->sc_requeue108_published[i]=0;
  sc->sc_submit116[i]=sc->sc_done116[i]=sc->sc_cookie116[i]=0;
  sc->sc_ready116[i]=sc->sc_pending122_ns[i]=0;
  sc->sc_export124_saved[i]=NULL; /* No dangling retired-generation pointer. */
 }
 /* Retire the previous immutable generation. Sleeping copyouts retain their
  * references; publish a fresh current export only after successful STOP. */
 fthd_retire129();
 sc->sc_irq102_touched=sc->sc_irq102_disable_attempted=sc->sc_irq102_disable_ok=0;
 if(fthd_irq102_enable(sc))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 /* Linux start_channel begins with CAMERA_CONFIG_GET for both reported
  * sensor configs. The second request carries the previous returned payload. */
 memset(tx,0,sizeof(tx));tx[1]=0x106;
 if(fthd_cmd124(sc,slots,tx,104,104,camera))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 if(camera[3] || camera[4]!=0x02d00500U)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 config_size=camera[4];
 for(i=0;i<26;i++)tx[i]=camera[i];
 tx[3]=1;
 if(fthd_cmd124(sc,slots,tx,104,104,camera) ||
     camera[3]!=1 || camera[4]!=0x01680280U)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 /* Keep the verified dimensions returned for config 0. */
 for(i=0;i<nitems(pipeline);i++) {
  memset(tx,0,sizeof(tx));tx[1]=pipeline[i].opcode;tx[3]=pipeline[i].value;
  if(pipeline[i].opcode==0x801 &&
      fthd_crop63_geometry(sc,config_size,tx,"RESTART124 CROP")!=0)
   return fthd_lat70_finish(lat70_start,lat70_stop,EINVAL);
  if(i==2){tx[3]=fthd_profile(sc)->width;tx[4]=fthd_profile(sc)->height;tx[6]=1;tx[7]=(2 * fthd_profile(sc)->width);tx[8]=fthd_profile(sc)->width;tx[9]=0x7ff;}
  if(fthd_cmd124(sc,slots,tx,pipeline[i].bytes,pipeline[i].bytes,NULL))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 }
 memset(tx,0,sizeof(tx));tx[1]=0x100;
 if(fthd_cmd124(sc,slots,tx,12,8,NULL))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 sc->sc_start88_completed=1;
 if(fthd_settle133(sc))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);

 for(i=0;i<6;i++) {
  unsigned int bytes=i==4?12:16;
  memset(tx,0,sizeof(tx));tx[1]=ctrl[i];tx[3]=vals[i];
  if(fthd_cmd124(sc,slots,tx,bytes,bytes,NULL))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 }
 /* Consume unexpected late messages before touching either host DMA buffer.
  * A previous-session cookie fails closed in fthd_return88. */
 if(fthd_service88(sc) || sc->sc_cancel124 || !sc->sc_video119_open)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 for(i=0;i<2;i++) {
  struct fthd_channel39 *ch=&sc->sc_channels[3];
  if(ch->index!=(first_h2t+i)%64)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  entry=ch->offset+ch->index*64;
  for(j=0;j<3;j++)old[j]=fthd_read88(sc,entry+j*4);
  if(old[0]!=sc->sc_slot116[ch->index] || !(old[0]&1))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  memset(sc->sc_dma86->buf[i].kva,0,FTHD85_BYTES);
  bus_dmamap_sync(sc->sc_dmat,sc->sc_dma86->buf[i].map,0,FTHD85_BYTES,
      BUS_DMASYNC_PREREAD|BUS_DMASYNC_PREWRITE);
  base=sc->sc_desc124[i];memset(tx,0,sizeof(tx));
  tx[0]=tx[1]=1;tx[2]=sc->sc_dma86->isp_address[i];
  tx[8]=1;tx[9]=2;tx[10]=fthd_cookie124(sc)+i;
  for(j=0;j<96;j++)fthd_write88(sc,base+j*4,tx[j]);
  for(j=0;j<96;j++)if(fthd_read88(sc,base+j*4)!=tx[j])return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  if(!fthd_same88(sc,entry,old))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  fthd_write88(sc,entry+4,0x180);fthd_write88(sc,entry+8,0x30000000);
  sc->sc_buf88_published[i]=1;sc->sc_slot116[ch->index]=base|1U;
  fthd_write88(sc,entry,base);ch->index=(ch->index+1)%64;fthd_door88(sc,2);
  if(fthd_wait88(sc,entry,base))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 }
 wait_start=fthd_clock116();
 for(i=0;i<=5000;i++) {
  if(fthd_service88(sc)) return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  if(sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1]) break;
  if(sc->sc_worker133 && fthd_clock116()-wait_start>=5000000000ULL){i=5001;break;}
  if(i<5000 && fthd_pause133(sc,2))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 }
 if(i>5000 || sc->sc_queue112_produced!=2 || sc->sc_live111->hdr[1]!=2)return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 fthd_lat64_end(lat70_start,0);lat70_start=0;
 sc->sc_run110_initial=1;

 if(fthd_requeue108(sc))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
 lat70_stop=fthd_lat64_begin(sc,202,0,0);
 sc->sc_stop107_attempted=1;
 for(i=0;i<7;i++) {
  memset(tx,0,sizeof(tx));tx[1]=stop[i];
  if(fthd_cmd124(sc,slots,tx,12,i?12:8,NULL))return fthd_lat70_finish(lat70_start,lat70_stop,EIO);
  sc->sc_stop107_completed++;
 }

 return fthd_lat70_finish(lat70_start,lat70_stop,0);
}

static int
fthd_restart124(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,6,0,0);
 int error=fthd_restart124_lat64_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

/* Read-only resource audit of the completed restart epoch. No restart, ACK, sync,
 * descriptor/command/payload writes, index reset or resource release here. */
static int
fthd_audit129_lat64_impl(struct facetimehd_softc *sc)
{
 uint32_t *words=NULL,cookie,base,entry;unsigned int i,j,n=0,used=0,retired=0;
 uint64_t refs=0;int error=EIO;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_session124<2 || sc->sc_session124>FTHD131_SESSIONS || !sc->sc_restart124_attempted ||
     (sc->sc_run110_state!=4 && !(sc->sc_run110_state==2 &&
      sc->sc_session124<FTHD131_SESSIONS && sc->sc_pending131==sc->sc_session124+1)))goto out;
 if((error=fthd_boundary123(sc))!=0){goto out;}
 error=EIO;

 if(sc->sc_cmd128_active || sc->sc_cmd128_published!=37 || sc->sc_cmd128_completed!=37 ||
     sc->sc_cmd128_reuses!=(sc->sc_session124==2?29U:37U) || sc->sc_h2tstart129>=64 ||
     sc->sc_desc124[0]<FTHD88_ARENA || (sc->sc_desc124[0]&4095) ||
     (uint64_t)sc->sc_desc124[0]+4096!=sc->sc_desc124[1] ||
     (uint64_t)sc->sc_desc124[1]+4096!=sc->sc_cmd128_base ||
     (uint64_t)sc->sc_cmd128_base+0x8000!=sc->sc_shm88_next ||
     sc->sc_shm88_next>sc->sc_fwsz || sc->sc_shm88_next>FTHD125_LIMIT ||
     sc->sc_shm88_count || sc->sc_reused127!=0x70 || sc->sc_freed88!=0x70)goto out;
 for(i=0;i<2;i++) {
  cookie=fthd_cookie124(sc)+2*sc->sc_submit116[i]+i;
  if(sc->sc_submit116[i]>fthd_perbuf122(sc) || sc->sc_cookie116[i]!=cookie ||
      sc->sc_pending122_ns[i] || !sc->sc_buf88_published[i] ||
      sc->sc_export124_saved[i])goto out;
 }

 for(i=0;i<2;i++) {
  struct fthd_export129_generation *g=&fthd_export129_slots[i];
  if(!g->used){if(g->refs || g->retired || g->data[0] || g->data[1])goto out;continue;}
  used++;refs+=g->refs;retired+=!!g->retired;
  if(!g->data[0] || !g->data[1] || g->data[0]==g->data[1] ||
      (g->retired && !g->refs) || (!g->retired && g!=fthd_export129_current))goto out;
  for(j=0;j<i;j++)if(fthd_export129_slots[j].used &&
      (g->data[0]==fthd_export129_slots[j].data[0] || g->data[0]==fthd_export129_slots[j].data[1] ||
       g->data[1]==fthd_export129_slots[j].data[0] || g->data[1]==fthd_export129_slots[j].data[1]))goto out;
 }
 if(fthd_export129_current) {
  if((fthd_export129_current!=&fthd_export129_slots[0] && fthd_export129_current!=&fthd_export129_slots[1]) ||
      !fthd_export129_current->used || fthd_export129_current->retired ||
      fthd_export105_hook!=fthd_export105 ||
      fthd_export105_data[0]!=fthd_export129_current->data[0] ||
      fthd_export105_data[1]!=fthd_export129_current->data[1])goto out;
 } else if(fthd_export105_hook || fthd_export105_data[0] || fthd_export105_data[1])goto out;
 words=malloc(400*sizeof(*words),M_DEVBUF,M_NOWAIT);
 if(!words){error=ENOMEM;goto out;}

 for(i=0;i<2;i++)for(j=0;j<96;j++)words[n++]=fthd_read88(sc,sc->sc_desc124[i]+j*4);
 for(i=0;i<8;i++)for(j=0;j<26;j++)words[n++]=fthd_read88(sc,sc->sc_cmd128_base+i*4096+j*4);
 n=0;
 for(i=0;i<2;i++) {
  uint32_t *d=&words[i*96];
  if(d[2]!=sc->sc_dma86->isp_address[i] || d[8]!=1 || d[9]!=2 ||
      d[10]!=sc->sc_cookie116[i] || d[11])goto out;
  for(j=0;j<96;j++)if(words[n++]!=fthd_read88(sc,sc->sc_desc124[i]+j*4))goto out;
 }
 for(i=0;i<8;i++) {
  base=sc->sc_cmd128_base+i*4096;entry=sc->sc_channels[1].offset+i*64;
  if(sc->sc_cmd128_state[i]!=2 || fthd_read88(sc,entry)!=(base|1U) ||
      fthd_read88(sc,entry+4)>104 || fthd_read88(sc,entry+8)>104 ||
      words[n] || words[n+1]!=sc->sc_cmd128_op[i])goto out;
  for(j=0;j<26;j++)if(words[n++]!=fthd_read88(sc,base+j*4))goto out;
 }
 error=0;
out:
 if(words)free(words,M_DEVBUF,400*sizeof(*words));

 return error;
}

static int
fthd_audit129(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,2,0,0);
 int error=fthd_audit129_lat64_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

static int
fthd_restart132_lat64_impl(struct facetimehd_softc *sc)
{
 int error=EIO,cleanup;unsigned int i,ready=0;
 uint32_t next;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_run110_state!=2 || sc->sc_session124<1 ||
     sc->sc_session124>=FTHD131_SESSIONS || sc->sc_pending131!=sc->sc_session124+1)goto out;
 if(sc->sc_cancel124 || !sc->sc_video119_open){error=ECANCELED;goto out;}
 if((error=fthd_reopen54_check(sc,3))!=0)goto out;
 /* Preserve the completed epoch until both fresh checks have passed.
  * Pending is consumed before enqueue; any failure is terminal, never retried. */
 if(sc->sc_session124>=2) {
  if((error=fthd_audit129(sc))!=0)goto out;
 } else if((error=fthd_boundary123(sc))!=0)goto out;
 if((error=fthd_cookie_plan204(sc,&next))!=0)goto out;
 if((error=fthd_aspm98_check(sc,"repeat131-preflight"))!=0)goto out;

 /* Commit the pool history offset only after the restart audits.
  * A failed admission never advances either counter. */
 if (sc->sc_read_prefix == sc->sc_session124)
  sc->sc_read_epochs = sc->sc_read_prefix;
 if (sc->sc_read_mmap_parent) {
  if (sc->sc_meta54_status[12] == 2)
   sc->sc_read_epochs++;
  else
   sc->sc_read_mmap_parent = 0;
 }
 sc->sc_cookie_base204=next;
 sc->sc_session124=sc->sc_pending131;sc->sc_pending131=0;
 sc->sc_restart124_attempted=0;
 sc->sc_run110_state=3;sc->sc_run110_error=EIO;
 error=fthd_restart124(sc);
 cleanup=fthd_irq102_disable(sc,"restart124-exit");
 if(!error && cleanup)error=cleanup;
 if(!error)fthd_snapshot105(sc);
 for(i=0;i<8;i++)if(sc->sc_cmd128_state[i]==2)ready|=1U<<i;

out:
 return error;
}

static int
fthd_restart132(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,5,0,0);
 int error=fthd_restart132_lat64_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

/* One queue/worker/completion path for native first/restart and private start.
 * Hardware preparation remains in first/restart adapters to preserve MMIO and
 * firmware command ordering. A failed attempt is terminal; no automatic retry. */
static int
fthd_first132(struct facetimehd_softc *sc)
{
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_run110_state!=2 || sc->sc_pending131!=1 || sc->sc_session124 ||
     sc->sc_live111 || sc->sc_queue112_ready)return EIO;
 for(unsigned int i=0;i<8;i++)if(sc->sc_queue112[i])return EIO;
 sc->sc_session124=sc->sc_video120_active?1U:0U; /* Private capture is not restartable. */
 sc->sc_pending131=0;
 sc->sc_run110_state=3;sc->sc_run110_error=EIO;
 if (sc->sc_first54_snap == FTHD_SNAP_ARMED &&
     !sc->sc_auto55_spare_dma && !sc->sc_active56_front &&
     !sc->sc_isp_started && !sc->sc_dma86 && !sc->sc_dma85_attempted) {
  int error = fthd_dma85_alloc(sc, &sc->sc_dma355_prepared);
  if (error) {
   if (error == ENOMEM)
    sc->sc_first54_snap = FTHD_SNAP_FAILED;
   printf("%s: DMA buffer allocation failed: error %d (ISP started %d, DMA ready %d)\n", sc->sc_dev.dv_xname, error, sc->sc_isp_started, sc->sc_dma86_ready);
   return error;
  }
 }
#ifdef FTHD_ACTIVE57
 if(sc->sc_active56_front && sc->sc_active56_front->sc_reuse57_live) {
  if(fthd_repeat57_snapshots(sc))return EIO;
  goto snapshots_ready57;
 }
#endif

 if (sc->sc_auto55_spare_live) {
  sc->sc_live111 = sc->sc_auto55_spare_live;
  sc->sc_auto55_spare_live = NULL;
  memset(sc->sc_live111, 0, sizeof(*sc->sc_live111));
  for (unsigned int i = 0; i < 8; i++) {
   sc->sc_queue112[i] = sc->sc_auto55_spare_queue[i];
   sc->sc_auto55_spare_queue[i] = NULL;
   memset(sc->sc_queue112[i], 0, sizeof(*sc->sc_queue112[i]));
  }
  goto snapshots_ready55;
 }
 sc->sc_live111=malloc(sizeof(*sc->sc_live111),M_DEVBUF,M_NOWAIT|M_ZERO);
 if(!sc->sc_live111) {
  if (sc->sc_first54_snap == FTHD_SNAP_ARMED)
   sc->sc_first54_snap = FTHD_SNAP_FAILED;

  return ENOMEM;
 }
 for(unsigned int i=0;i<8;i++) {
  sc->sc_queue112[i]=malloc(sizeof(*sc->sc_queue112[i]),M_DEVBUF,M_NOWAIT|M_ZERO);
  if(!sc->sc_queue112[i]) {
   /* None of these snapshots is published before the pipeline runs. */
   for(unsigned int j=0;j<i;j++) {
    free(sc->sc_queue112[j],M_DEVBUF,sizeof(*sc->sc_queue112[j]));sc->sc_queue112[j]=NULL;
   }
   free(sc->sc_live111,M_DEVBUF,sizeof(*sc->sc_live111));sc->sc_live111=NULL;
   if (sc->sc_first54_snap == FTHD_SNAP_ARMED)
    sc->sc_first54_snap = FTHD_SNAP_FAILED;

   return ENOMEM;
  }
 }
#ifdef FTHD_ACTIVE57
snapshots_ready57:
#endif
snapshots_ready55:
 sc->sc_queue112_ready=1;

 sc->sc_live111->hdr[0]=1;sc->sc_live111->hdr[2]=fthd_frame_bytes(sc);
 sc->sc_live111->hdr[3]=fthd_profile(sc)->width;sc->sc_live111->hdr[4]=fthd_profile(sc)->height;
 sc->sc_live111->hdr[5]=0x56595559U;

 fthd_run110(&sc->sc_dev);

 return sc->sc_run110_error;
}

static int
fthd_queue132_start(struct facetimehd_softc *sc, unsigned int requested,
    int native, int *retry_first)
{
 int error;uint32_t next;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_worker133 || !sc->sc_run110_registered || requested<1 || requested>FTHD131_SESSIONS ||
     sc->sc_pending131)return EIO;
 if(native && !sc->sc_video119_open)return ENXIO;
 if(requested==1) {
  if(sc->sc_run110_state!=1 || sc->sc_session124 || sc->sc_video120_active ||
      (!native && sc->sc_video119_open))return EBUSY;
 } else if(!native || !sc->sc_video120_active || sc->sc_run110_state!=4 ||
     requested!=sc->sc_session124+1)return EBUSY;
 if(requested>=2 && (error=fthd_cookie_plan204(sc,&next))!=0)return error;
 if(native){sc->sc_video120_active=1;sc->sc_stream122=1;}
 sc->sc_pending131=requested;sc->sc_cancel124=0;
 if(requested>=2){sc->sc_hide124_tail=1;sc->sc_boundary123_probe=0;}
 sc->sc_run110_state=2;
 error=kthread_create(fthd_worker132,sc,NULL,"fthd132");
 /* Only ordinary FIRST54 supplies retry_first, after phase 1 admission. */
 if (error && retry_first != NULL) {
  sc->sc_video120_active = sc->sc_stream122 = 0;
  sc->sc_pending131 = 0;
  sc->sc_run110_state = 1;
  *retry_first = 1;
  return error; /* Caller restores MMAP state before notifying waiters. */
 }
 if(error){sc->sc_run110_error=error;sc->sc_run110_state=5;}

 fthd_notify121(sc);return error;
}

static int
fthd_queue132(struct facetimehd_softc *sc, unsigned int requested, int native)
{
 return fthd_queue132_start(sc, requested, native, NULL);
}

/* Shared one-shot start for direct read and readiness registration. */
static int
fthd_read_start_admitted(struct facetimehd_softc *sc)
{
 int error=0;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_video119_open)return ENXIO;
 if(sc->sc_pool145_count||sc->sc_pool145_busy)return EBUSY;
 if(sc->sc_boundary123_probe) {
  if(sc->sc_run110_state!=4)return EOPNOTSUPP;
  if(sc->sc_session124<1 || sc->sc_session124>FTHD131_SESSIONS || sc->sc_pending131)return EIO;
  if((error=fthd_reopen54_check(sc,2))!=0)return error;
  if(!sc->sc_boundary123_reported) {
   sc->sc_boundary123_reported=1;
   sc->sc_boundary123_error=sc->sc_session124==1?fthd_boundary123(sc):fthd_audit129(sc);
  }
  if(sc->sc_boundary123_error)return sc->sc_boundary123_error;
  if(sc->sc_session124==FTHD131_SESSIONS)return EOPNOTSUPP;
  return fthd_queue132(sc,sc->sc_session124+1,1);
 }
 if(!sc->sc_video120_active) {
  if(sc->sc_run110_state!=1)return EBUSY;
  return fthd_queue132(sc,1,1);
 }
 fthd_notify121(sc);
 return error;
}
static int
fthd_video121_start(void *v)
{
 struct facetimehd_softc *sc=v;
 int error;

 KERNEL_ASSERT_LOCKED();
 error=fthd_meta54_prepare(sc,2);
 if(error)return error;
 return fthd_read_start_admitted(sc);
}
/* STAGE120: process-context read, immutable private copy across uiomove.
 * BKL protects FIFO ownership. A successful copy acknowledges only the same
 * head sequence; overflow while copyout sleeps must never pop a newer frame.
 * This callback never exposes device mappings or keeps a pointer in MI video.
 */
static int
fthd_video120_read(void *v, struct uio *uio, int flags, int (*record)(void))
{
 struct facetimehd_softc *sc=v;
 uint8_t *snapshot=NULL;
 size_t bytes;
 uint32_t seq;
 int error=0;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_video119_open)return ENXIO;
 if(!record)return EINVAL;
 if(!uio->uio_resid)return 0;
 if(sc->sc_video120_busy)return EBUSY;
 /* Metadata admission checks that no reader owns the FIFO. */
 error=fthd_meta54_prepare(sc,2);
 if(error)return error;
 if(sc->sc_video120_busy)return EBUSY;
 sc->sc_video120_busy=1;
 error=fthd_read_start_admitted(sc);
 if(error)goto out;
 for(;;) {
  if(!sc->sc_video119_open){error=EIO;goto out;}
  if(sc->sc_queue112_count && !sc->sc_hide124_tail)break;
  if(sc->sc_run110_state==5){error=sc->sc_run110_error?sc->sc_run110_error:EIO;goto out;}
  if(sc->sc_run110_state==4)goto out; /* EOF after draining queued frames. */
  if(sc->sc_run110_state!=2 && sc->sc_run110_state!=3){error=EIO;goto out;}
  if(flags&IO_NDELAY){error=EWOULDBLOCK;goto out;}
  error=tsleep_nsec(sc,PWAIT|PCATCH,"fthdread",INFSLP);
  if(error)goto out;
 }
 bytes=uio->uio_resid<fthd_frame_bytes(sc)?(size_t)uio->uio_resid:fthd_frame_bytes(sc);
 snapshot=malloc(bytes,M_DEVBUF,M_NOWAIT);
 if(!snapshot){error=ENOMEM;goto out;}
 seq=sc->sc_queue112[sc->sc_queue112_head]->hdr[1];
 if(record())memcpy(snapshot,sc->sc_queue112[sc->sc_queue112_head]->pixels,bytes);
 else memset(snapshot,0,bytes); /* Preserve kern.video.record policy. */
 error=uiomove(snapshot,bytes,uio);
 if(!error) {
  sc->sc_video120_delivered++;
  if(sc->sc_queue112_count && sc->sc_queue112[sc->sc_queue112_head]->hdr[1]==seq) {
   sc->sc_queue112_head=(sc->sc_queue112_head+1)%8;
   sc->sc_queue112_count--;sc->sc_queue112_acked++;
  }
 }
out:
 if(snapshot)free(snapshot,M_DEVBUF,bytes);
 sc->sc_video120_busy=0;
 fthd_notify121(sc);
 return error;
}

/* STAGE153: optional blocking dequeue. No pool pointer or ownership is kept
 * across tsleep. BKL covers condition->sleep; producer/OFF/worker notify the
 * same channel. Generation changes prevent an old waiter consuming a new epoch.
 */
static int
fthd_video153_dqbuf(void *v,struct v4l2_buffer *b,int flags,int (*record)(void))
{
 struct facetimehd_softc *sc=v;unsigned int generation;int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(b->type!=V4L2_BUF_TYPE_VIDEO_CAPTURE||b->memory!=V4L2_MEMORY_MMAP||!record||!sc->sc_pool145_count)return EINVAL;
 if(sc->sc_dq153_busy||sc->sc_pool145_busy||sc->sc_video120_busy)return EBUSY;
 generation=sc->sc_dq153_generation;sc->sc_dq153_busy=1;
 for(;;) {
  if(!sc->sc_video119_open){error=ENXIO;break;}
  if(generation!=sc->sc_dq153_generation||sc->sc_stream152_stopping){error=ECANCELED;sc->sc_dq153_cancels++;break;}
#ifdef FTHD_ACTIVE56
  if(fthd_active56_paused(sc)) {
   if(flags&FNONBLOCK){error=EAGAIN;sc->sc_dq153_eagain++;break;}
   sc->sc_dq153_waits++;
   error=tsleep_nsec(&sc->sc_dq153_busy,PWAIT|PCATCH,"fthd56dq",INFSLP);
   if(error){if(error==EINTR||error==ERESTART)sc->sc_dq153_signals++;break;}
   continue;
  }
#endif

  if(sc->sc_run110_state==5||sc->sc_mmap151_error){error=sc->sc_run110_error?sc->sc_run110_error:EIO;break;}
  if(sc->sc_mmap154_error){error=sc->sc_mmap154_error;break;}
  if(sc->sc_done149_count){error=fthd_video148_dqbuf(sc,b,record);if(!error)sc->sc_dq153_completed++;break;}
  if(sc->sc_mmap154_eof||sc->sc_run110_state==4){error=EPIPE;break;}
  if(flags&FNONBLOCK){error=EAGAIN;sc->sc_dq153_eagain++;break;}
  if(!sc->sc_stream152_started){error=EINVAL;break;}
  if(sc->sc_run110_state==4){error=EPIPE;break;}
  if(sc->sc_run110_state!=2&&sc->sc_run110_state!=3){error=EIO;break;}
  sc->sc_dq153_waits++;
  error=tsleep_nsec(&sc->sc_dq153_busy,PWAIT|PCATCH,"fthddq",INFSLP);
  if(error){if(error==EINTR||error==ERESTART)sc->sc_dq153_signals++;break;}
 }
 sc->sc_dq153_busy=0;
 return error;
}
/* STAGE152: experimental standard ioctl lifecycle. Keep CPU mappings/pool
 * across STREAMOFF; only close/REQBUFS0 retires exposed pages. STREAMING is
 * not advertised until blocking-DQBUF/error semantics and lifetime are ready.
 */
static void
fthd_video152_reset(struct facetimehd_softc *sc)
{
 KERNEL_ASSERT_LOCKED();
 memset(sc->sc_queue147,0,sizeof(sc->sc_queue147));
 sc->sc_queue147_head=sc->sc_queue147_count=sc->sc_queue147_mask=0;
 memset(sc->sc_done149,0,sizeof(sc->sc_done149));memset(sc->sc_done149_seq,0,sizeof(sc->sc_done149_seq));
 memset(sc->sc_done162_us,0,sizeof(sc->sc_done162_us));
 sc->sc_done149_head=sc->sc_done149_count=sc->sc_done149_mask=0;
 sc->sc_mmap151_mode=0;sc->sc_stream152_started=sc->sc_stream152_stopping=0;
 sc->sc_mmap154_eof=1;sc->sc_mmap154_error=0;
 sc->sc_dq153_generation++;
 fthd_video150_notify(sc);
}
static int
fthd_video152_streamon_lat70_impl(void *v,int type)
{
 struct facetimehd_softc *sc=v;uint32_t *q=sc->sc_mmap54_status;unsigned int mask,epoch;int error;
 KERNEL_ASSERT_LOCKED();
 if(type!=V4L2_BUF_TYPE_VIDEO_CAPTURE)return EINVAL;
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
#ifdef FTHD_REOPEN58
 if(sc->sc_active56_status[2]==6 && sc->sc_open58_status[2]>sc->sc_open58_status[21])return fthd_open58_streamon(sc);
#endif

 if(q[2])return EALREADY;
 if(sc->sc_stream152_started||sc->sc_stream152_stopping||sc->sc_mmap151_mode||
     sc->sc_worker133||sc->sc_pending131||sc->sc_video120_busy||sc->sc_pool145_busy||
     sc->sc_diag149_sequence)return EBUSY;
 if(sc->sc_run110_state==4&&sc->sc_session124>=FTHD131_SESSIONS)return EOPNOTSUPP;
 if(sc->sc_pool145_count<2||sc->sc_pool145_count>4)return EINVAL;
 mask=(1U<<sc->sc_pool145_count)-1;
 if(sc->sc_pool146_exposed!=mask||sc->sc_queue147_mask!=mask||
     sc->sc_queue147_count!=sc->sc_pool145_count||sc->sc_done149_count||sc->sc_done149_mask)return EINVAL;
 if(sc->sc_run110_state==1 && !sc->sc_session124)return fthd_first54_streamon(sc);
 /* Cold retained repeats and the separately bounded recovered path.
  * Hardware admission MUST precede any current-ring aperture reads.
  */
 if(sc->sc_run110_state!=4 || !sc->sc_video120_active || sc->sc_session124<1 || sc->sc_session124>=FTHD131_SESSIONS ||
     !sc->sc_boundary123_probe)return EBUSY;
 q[2]=1;q[3]=EIO;
 error=fthd_reopen54_check(sc,2);
 if(error){q[3]=(uint32_t)error;return error;}
 sc->sc_boundary123_reported=1;error=sc->sc_session124==1?fthd_boundary123(sc):fthd_audit129(sc);
 sc->sc_boundary123_error=error;
 if(error){q[3]=(uint32_t)error;return error;}
 epoch=sc->sc_session124+1;
 sc->sc_dq153_completed=sc->sc_dq153_eagain=0;
 sc->sc_mmap151_source=sc->sc_mmap151_published=sc->sc_mmap151_skipped=sc->sc_mmap151_zeroed=0;
 sc->sc_mmap154_eof=sc->sc_mmap154_error=0;
 memset(sc->sc_wait179,0,sizeof(sc->sc_wait179));
 sc->sc_trace176[0]=FTHD181_ABI;sc->sc_trace176[1]=sc->sc_trace176[2]=0;
 sc->sc_wait176_prepare=sc->sc_wait176_sleep=sc->sc_wait176_resume=0;
 sc->sc_wait176_sleeps=sc->sc_wait176_rc=0;
 sc->sc_pause176_begin=sc->sc_pause176_end=sc->sc_pause176_n=0;
 sc->sc_pause176_kind=0;
 sc->sc_service175_n=sc->sc_service175_first=sc->sc_service175_last=0;
 sc->sc_busy175_n=sc->sc_busy175_first=sc->sc_busy175_last=0;
 sc->sc_busy175_context=0;
 sc->sc_read175_prev=sc->sc_read175_max=sc->sc_read175_max_end=0;
 sc->sc_wait174_start=sc->sc_wait174_end=sc->sc_wait174_irq=0;
 sc->sc_wait174_kind=sc->sc_wait174_pending=0;
 sc->sc_dma173_us=sc->sc_dma173_count=0;
 sc->sc_mmap151_error=0;sc->sc_mmap151_mode=1;sc->sc_stream152_started=1;
 sc->sc_dq153_generation++;
 q[3]=0;q[4]=1; /* commit before kthread_create may yield */
 error=fthd_queue132(sc,epoch,1);
 if(!error && q[50])error=fthd_second54_wait(sc);
 if(error){sc->sc_mmap151_mode=0;sc->sc_stream152_started=0;sc->sc_mmap154_eof=1;sc->sc_mmap154_error=error;}
 fthd_video150_notify(sc);
 q[3]=(uint32_t)error;q[4]=!error;

 return error;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_video152_streamon(void *v,int type)
{
 uint64_t seq=fthd_lat70_transition((struct facetimehd_softc *)v,6);
 int error=fthd_video152_streamon_lat70_impl(v,type);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}
static int
fthd_video152_streamoff_impl(void *v,int type)
{
 struct facetimehd_softc *sc=v;uint64_t deadline;int error;
 KERNEL_ASSERT_LOCKED();
 if(type!=V4L2_BUF_TYPE_VIDEO_CAPTURE)return EINVAL;
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(sc->sc_stream152_stopping)return EBUSY;
 if(!sc->sc_stream152_started) {
  if(sc->sc_worker133||sc->sc_pending131||sc->sc_mmap151_mode||
      (sc->sc_run110_state!=1&&sc->sc_run110_state!=4))return EBUSY;
  fthd_video152_reset(sc);return 0;
 }
 sc->sc_stream152_stopping=1;sc->sc_stop118_requested=1;
 fthd_video150_notify(sc);
 deadline=fthd_clock116()+60000000000ULL;
 while(sc->sc_run110_state==2||sc->sc_run110_state==3||sc->sc_worker133||sc->sc_pending131) {
  /* Restart preparation may reset old stop counters. Reassert after yields;
   * camera151 also observes stopping before any new CPU publication. */
  sc->sc_stop118_requested=1;
  if(sc->sc_run110_state==5&&!sc->sc_worker133)break;
  if(fthd_clock116()>=deadline)return ETIMEDOUT;
  error=tsleep_nsec(sc,PWAIT,"fthdoff",100000000ULL);
  if(error&&error!=EWOULDBLOCK)return error;
  if(!sc->sc_video119_open)return ENXIO;
 }
 if(sc->sc_run110_state!=4||sc->sc_run110_error||sc->sc_mmap151_error||
     sc->sc_stop107_completed!=7||!sc->sc_irq102_disable_ok||
     !sc->sc_stop118_observed||!sc->sc_stop118_drained||
     sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned)
  return sc->sc_run110_error?sc->sc_run110_error:EIO;

 fthd_video152_reset(sc);
 return 0;
}
static int
fthd_video152_streamoff_lat70_impl(void *v,int type)
{
 struct facetimehd_softc *sc=v;uint32_t *q=sc->sc_mmap54_status;int error;
 KERNEL_ASSERT_LOCKED();
 if(type!=V4L2_BUF_TYPE_VIDEO_CAPTURE)return EINVAL;
#ifdef FTHD_IO59
 if(sc->sc_active56_status[2])return fthd_io59_streamoff(sc);
#endif
#ifdef FTHD_ACTIVE56
 if(sc->sc_active56_status[2]) {
  error=fthd_active56_stop(sc);
  if(error){fthd_active56_fail(sc,error);return error;}
  if(sc->sc_active56_status[2]!=6)return EBUSY;
  fthd_video152_reset(sc);q[8]=q[10]=1;q[9]=0;return 0;
 }
#endif

 if(!q[2])return fthd_video152_streamoff_impl(v,type);
 if(q[8])return EALREADY;
 q[8]=1;q[9]=EIO;
 error=fthd_video152_streamoff_impl(v,type);q[9]=(uint32_t)error;q[10]=!error;

 return error;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_video152_streamoff(void *v,int type)
{
 uint64_t seq=fthd_lat70_transition((struct facetimehd_softc *)v,7);
 int error=fthd_video152_streamoff_lat70_impl(v,type);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}

/*
 * CTRL205 no V4L2 controls: an unsupported control ID is EINVAL,
 * including the NEXT_CTRL query on an empty control list.
 */
static int
fthd_video205_queryctrl(void *v, struct v4l2_queryctrl *qc)
{
 (void)v;
 (void)qc;
 return EINVAL;
}

static int
fthd_video_g_selection(void *v, struct v4l2_selection *sel)
{
	struct facetimehd_softc *sc = v;
	uint32_t size = sc->sc_cam_sizes[0];
	if (!size) size = (720U << 16) | 1280U;
	uint32_t target = sel->target;

	if (sel->type != V4L2_BUF_TYPE_VIDEO_CAPTURE ||
	    (target != V4L2_SEL_TGT_CROP_BOUNDS &&
	     target != V4L2_SEL_TGT_CROP_DEFAULT && target != V4L2_SEL_TGT_CROP))
		return EINVAL;

	/* Until firmware replies, use the selected discrete profile. */
	memset(sel, 0, sizeof(*sel));
	sel->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	sel->target = target;
	if (target == V4L2_SEL_TGT_CROP)
		return fthd_crop63_rect(sc, size ? size : (fthd_profile(sc)->height << 16) | fthd_profile(sc)->width, &sel->r);
	if ((size & 0xffffU) && (size >> 16)) {
		sel->r.width = size & 0xffffU;
		sel->r.height = size >> 16;
	} else {
		sel->r.width = fthd_profile(sc)->width;
		sel->r.height = fthd_profile(sc)->height;
	}
	return 0;
}

static const struct video_hw_if fthd_video119_hw_if={
 .open=fthd_video119_open,.close=fthd_video119_close,
 .querycap=fthd_video119_querycap,.enum_fmt=fthd_video119_enum_fmt,
 .enum_fsizes=fthd_video119_fsizes,.enum_fivals=fthd_video119_fivals,
 .s_fmt=fthd_fmt_set,.g_fmt=fthd_fmt_get,
 .try_fmt=fthd_fmt_try,.s_parm=fthd_video119_setparm,
 .g_parm=fthd_video119_parm,.enum_input=fthd_video119_enum_input,
 .s_input=fthd_video119_s_input,.g_input=fthd_video119_g_input,
 .get_bufsize=fthd_video119_bufsize,.start_read=fthd_video121_start,
 .reqbufs=fthd_video145_reqbufs,.querybuf=fthd_video145_querybuf,
 .mmap_object=fthd_capture_attach,
 .mappage=fthd_video146_mappage,.qbuf=fthd_video147_qbuf,
 .streamon=fthd_video152_streamon,.streamoff=fthd_video152_streamoff,
 .dqbuf_frame=fthd_video148_dqbuf,.dqbuf_wait=fthd_video153_dqbuf,
 .read_frame=fthd_video120_read,
 .queryctrl=fthd_video205_queryctrl
};

extern int (*fthd_control110_hook)(int *, u_int, void *, size_t *, void *, size_t);
static struct facetimehd_softc *fthd_control110_sc;
static void
fthd_fw_mountroot(struct device *self)
{
 struct facetimehd_softc *sc=(struct facetimehd_softc *)self;
 if(self->dv_cfdata->cf_flags!=103 || !sc->sc_fw_pending || !sc->sc_ih134 ||
     fthd_control110_hook || fthd_control110_sc) {
  return;
 }
 /* Capture raw boot BARs before publishing the control hook. No writes. */
 { unsigned int i;
  for(i=0;i<6;i++)sc->sc_cam4_bootbars[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,0x10+i*4);
  sc->sc_cam4_saved=1;
 }
 sc->sc_run110_registered=1;sc->sc_run110_state=1;
 fthd_control110_sc=sc;
 membar_producer();fthd_control110_hook=fthd_control110;

 sc->sc_video119_child=video_attach_mi_selection(&fthd_video119_hw_if,sc,self,
     fthd_video_g_selection);

 fthd_recover54_boot(sc);
}
/* Bounded private snapshot:65424 bytes are kept off the kernel stack. */
static int
fthd_trace114(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,
    void *newp,size_t newlen)
{
 uint64_t *snap;int error;
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen) return EPERM;
 if(!oldp) {*oldlenp=sizeof(sc->sc_trace114);return 0;}
 if(*oldlenp<sizeof(sc->sc_trace114)) {
  *oldlenp=sizeof(sc->sc_trace114);return ENOMEM;
 }
 snap=malloc(sizeof(sc->sc_trace114),M_DEVBUF,M_NOWAIT);
 if(!snap) return ENOMEM;
 memcpy(snap,sc->sc_trace114,sizeof(sc->sc_trace114));
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(sc->sc_trace114));
 free(snap,M_DEVBUF,sizeof(sc->sc_trace114));
 return error;
}
/* STAGE117:8208-byte private snapshot, never an array on kernel stack. */
static int
fthd_timing113(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,
    void *newp,size_t newlen)
{
 uint64_t *snapshot;int error;
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen)return EPERM;
 if(!oldp){*oldlenp=sizeof(sc->sc_time113);return 0;}
 if(*oldlenp<sizeof(sc->sc_time113)){*oldlenp=sizeof(sc->sc_time113);return ENOMEM;}
 snapshot=malloc(sizeof(sc->sc_time113),M_DEVBUF,M_NOWAIT);
 if(!snapshot)return ENOMEM;
 memcpy(snapshot,sc->sc_time113,sizeof(sc->sc_time113));
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snapshot,sizeof(sc->sc_time113));
 free(snapshot,M_DEVBUF,sizeof(sc->sc_time113));
 return error;
}
/* Bounded FIFO of independent host copies. Slow readers never stall DMA.
 * Oldest queued frame is dropped on overflow; copyout never consumes it.
 * ACK is explicit and checked again after copyin may have slept.
 */
static void
fthd_push112(struct facetimehd_softc *sc)
{
 unsigned int slot;
 struct timespec now;
 if(!sc->sc_queue112_ready) return;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_ACTIVE56
 if(sc->sc_active56_front)fthd_active56_push(sc);
#endif

 fthd_camera151(sc);
 /* Host observation after POST/hash/latest copy, before FIFO copy.
  * This is not a sensor exposure timestamp. No sleep or allocation. */
 if(sc->sc_live111->hdr[1]>=1 && sc->sc_live111->hdr[1]<=1024) {
  nanouptime(&now);
  sc->sc_time113[1+sc->sc_live111->hdr[1]]=
      (uint64_t)now.tv_sec*1000000000ULL+(uint64_t)now.tv_nsec;
  sc->sc_time113[1]=sc->sc_live111->hdr[1];
 }
 if(sc->sc_queue112_count==8) {
  sc->sc_queue112_head=(sc->sc_queue112_head+1)%8;
  sc->sc_queue112_count--;sc->sc_queue112_dropped++;
 }
 slot=(sc->sc_queue112_head+sc->sc_queue112_count)%8;
 memcpy(sc->sc_queue112[slot],sc->sc_live111,sizeof(*sc->sc_live111));
 sc->sc_queue112_count++;sc->sc_queue112_produced++;
 if(sc->sc_video120_active){fthd_notify121(sc);wakeup(sc);}
}
static int
fthd_queue112(struct facetimehd_softc *sc,int node,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 struct fthd_live111 *snap;uint32_t q[8],seq;int error;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_video120_active && (node==4 || node==5))return EBUSY;
 if(node==5) {
  if(!newp || newlen!=sizeof(seq) || oldp || *oldlenp) return EINVAL;
  if((error=copyin(newp,&seq,sizeof(seq)))!=0) return error;
  if(sc->sc_video120_active)return EBUSY;
  if(!sc->sc_queue112_count ||
      sc->sc_queue112[sc->sc_queue112_head]->hdr[1]!=seq) return EAGAIN;
  sc->sc_queue112_head=(sc->sc_queue112_head+1)%8;
  sc->sc_queue112_count--;sc->sc_queue112_acked++;
  return 0;
 }
 if(newp || newlen) return EPERM;
 if(node==6) {
  q[0]=1;q[1]=8;q[2]=sc->sc_queue112_count;
  q[3]=q[2]?sc->sc_queue112[sc->sc_queue112_head]->hdr[1]:0;
  q[4]=q[2]?sc->sc_queue112[(sc->sc_queue112_head+q[2]-1)%8]->hdr[1]:0;
  q[5]=sc->sc_queue112_produced;q[6]=sc->sc_queue112_acked;q[7]=sc->sc_queue112_dropped;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!sc->sc_queue112_count) return EAGAIN;
 if(!oldp) {*oldlenp=sizeof(*snap);return 0;}
 if(*oldlenp<sizeof(*snap)) {*oldlenp=sizeof(*snap);return ENOMEM;}
 snap=malloc(sizeof(*snap),M_DEVBUF,M_NOWAIT);
 if(!snap) return ENOMEM;
 memcpy(snap,sc->sc_queue112[sc->sc_queue112_head],sizeof(*snap));
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(*snap));
 free(snap,M_DEVBUF,sizeof(*snap));
 return error;
}
/* Root gate and BKL are provided by the unchanged kern_sysctl hook.
 * Request acceptance is asynchronous, not a stop-completion indication. */
static int
fthd_stop118(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,
    void *newp,size_t newlen)
{
 uint32_t q[8];int cmd,error;
 KERNEL_ASSERT_LOCKED();
 if(!newp && !newlen) {
  q[0]=1;q[1]=sc->sc_stop118_requested;q[2]=sc->sc_stop118_observed;
  q[3]=sc->sc_stop118_cutoff;q[4]=sc->sc_stop118_returns;q[5]=sc->sc_stop118_drained;
  q[6]=sc->sc_submit116[0]+sc->sc_submit116[1];q[7]=sc->sc_requeue108_returned;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=1)return EINVAL;
 /* copyin may sleep: all state checks must follow it. */
 if(sc->sc_run110_state==5)return EBUSY;
 if(sc->sc_stop118_requested)return 0;
 if((sc->sc_run110_state!=2 && sc->sc_run110_state!=3) || sc->sc_stop107_attempted)return EBUSY;
 sc->sc_stop118_requested=1;
 return 0;
}
/* Root-only bounded MMAP experiment, not public STREAMON. First epoch only.
 * Status is12 words; command151 starts once after every buffer is mapped/queued.
 */
static int
fthd_mmap151(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[12];int command,error;unsigned int mask;
 KERNEL_ASSERT_LOCKED();
 if(!newp&&!newlen) {
  q[0]=1;q[1]=sc->sc_mmap151_mode;q[2]=sc->sc_mmap151_source;
  q[3]=sc->sc_mmap151_published;q[4]=sc->sc_mmap151_skipped;q[5]=sc->sc_mmap151_zeroed;
  q[6]=sc->sc_done149_count;q[7]=sc->sc_queue147_count;q[8]=sc->sc_mmap151_error;
  q[9]=sc->sc_run110_state;q[10]=sc->sc_worker133;q[11]=sc->sc_stop118_requested;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!oldlenp||oldp||*oldlenp||!newp||newlen!=sizeof(command))return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=151)return EINVAL;
 if(!sc->sc_run110_registered||!sc->sc_video119_open)return ENXIO;
 if(sc->sc_run110_state!=1||sc->sc_video120_active||sc->sc_session124||
     sc->sc_worker133||sc->sc_pending131||sc->sc_video120_busy||sc->sc_pool145_busy||
     sc->sc_mmap151_mode||sc->sc_diag149_sequence)return EBUSY;
 if(sc->sc_pool145_count<2||sc->sc_pool145_count>4)return EINVAL;
 mask=(1U<<sc->sc_pool145_count)-1;
 if(sc->sc_pool146_exposed!=mask||sc->sc_queue147_mask!=mask||
     sc->sc_queue147_count!=sc->sc_pool145_count||sc->sc_done149_count||
     sc->sc_done149_mask)return EINVAL;
 sc->sc_mmap151_mode=1;
 sc->sc_mmap151_source=sc->sc_mmap151_published=sc->sc_mmap151_skipped=sc->sc_mmap151_zeroed=0;
 sc->sc_mmap151_error=0;
 error=fthd_queue132(sc,1,1);
 if(error)sc->sc_mmap151_mode=0;

 return error;
}
#ifdef FTHD_VM156
extern void udv_video156_snapshot(uint32_t *);
static int
fthd_vm156(void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *snap;int error;const size_t bytes=(8U+256U*8U)*sizeof(uint32_t);
 KERNEL_ASSERT_LOCKED();
 if(suser(curproc))return EPERM;
 if(newp||newlen)return EPERM;
 if(!oldp){*oldlenp=bytes;return 0;}
 if(*oldlenp<bytes){*oldlenp=bytes;return ENOMEM;}
 snap=malloc(bytes,M_DEVBUF,M_NOWAIT);if(!snap)return ENOMEM;
 udv_video156_snapshot(snap);
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,bytes);
 free(snap,M_DEVBUF,bytes);return error;
}
#endif
static int
fthd_trace176(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,
    void *newp,size_t newlen)
{
 size_t bytes;
 uint64_t *snapshot;
 int error;
 if(newp||newlen)return EPERM;
 bytes=(3+FTHD176_WORDS*sc->sc_trace176[1])*sizeof(uint64_t);
 if(!oldp){*oldlenp=bytes;return 0;}
 if(*oldlenp<bytes){*oldlenp=bytes;return ENOMEM;}
 snapshot=malloc(bytes,M_DEVBUF,M_NOWAIT);
 if(!snapshot)return ENOMEM;
 memcpy(snapshot,sc->sc_trace176,bytes);
 error=sysctl_rdstruct(oldp,oldlenp,NULL,snapshot,bytes);
 free(snapshot,M_DEVBUF,bytes);
 return error;
}

#ifdef FTHD_ACPI184
extern void fthd_acpi184_snapshot(uint64_t *);

static int
fthd_acpi184_read(void *oldp, size_t *oldlenp, void *newp, size_t newlen)
{
	const size_t bytes = (3 + 8192 * 7) * sizeof(uint64_t);
	uint64_t *snap;
	int error;

	if (suser(curproc) || newp || newlen)
		return EPERM;
	if (!oldp) {
		*oldlenp = bytes;
		return 0;
	}
	if (*oldlenp < bytes)
		return ENOMEM;
	snap = malloc(bytes, M_DEVBUF, M_NOWAIT | M_ZERO);
	if (!snap)
		return ENOMEM;
	fthd_acpi184_snapshot(snap);
	error = sysctl_rdstruct(oldp, oldlenp, NULL, snap, bytes);
	free(snap, M_DEVBUF, bytes);
	return error;
}
#endif

/* CAM4: root-only, explicit read-only snapshots; never touch the DDR aperture.
 * Nodes 18/19 share the existing kern_sysctl root gate and kernel lock.
 * PCI configuration snapshot is non-atomic. S2 reads are optional and guarded.
 */
static uint32_t
fthd_cam4_pmcsr(const uint32_t *pci)
{
 unsigned int ptr,i;uint64_t seen=0;uint32_t cap;
 if(pci[1]==0xffffffffU || !(pci[1]&0x00100000U))return 0xffffffffU;
 ptr=pci[0x34/4]&255U;
 for(i=0;i<48 && ptr;i++) {
  if(ptr<0x40 || ptr>0xf8 || (ptr&3) || (seen&(1ULL<<(ptr/4))))break;
  seen|=1ULL<<(ptr/4);cap=pci[ptr/4];
  if(cap==0xffffffffU)break;
  if((cap&255U)==1)return pci[ptr/4+1];
  ptr=(cap>>8)&255U;
 }
 return 0xffffffffU;
}
static const bus_size_t fthd_cam4_offsets[] = {
 0x4, 0xc, 0x14, 0x9c, 0xa8, 0x2444, 0x2810, 0x2814, 0x281c, 0x28b0, 0x28b4, 0x28b8, 0x3200, 0x3204, 0x3208, 0x9000, 0xd000, 0xd120, 0xd124
};
static int
fthd_cam4_snapshot(struct facetimehd_softc *sc,int node,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[142],pci[64],s2[8+2*nitems(fthd_cam4_offsets)];
 uint32_t pm;unsigned int i,rootvalid;
 size_t bytes=node==18?sizeof(q):sizeof(s2);
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 if(node!=18 && node!=19)return EINVAL;
 if(!oldp){*oldlenp=bytes;return 0;}
 if(*oldlenp<bytes){*oldlenp=bytes;return ENOMEM;}
 if(!sc->sc_cam4_saved)return ENXIO;
 if(node==19 && (sc->sc_run110_state!=1 || sc->sc_session124 ||
     !sc->sc_fw_pending || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_video119_open || sc->sc_video120_active || sc->sc_dma86))return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(node==18) {
  rootvalid=sc->sc_aspm98_done!=0;
  q[0]=0x43414d34U;q[1]=1;q[2]=18;q[3]=rootvalid;
  q[4]=sc->sc_run110_state;q[5]=sc->sc_session124;q[6]=sc->sc_fw_pending;q[7]=pm;
  for(i=0;i<6;i++)q[8+i]=sc->sc_cam4_bootbars[i];
  for(i=0;i<64;i++) {
   q[14+i]=pci[i];
   q[78+i]=rootvalid?pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,i*4):0xffffffffU;
  }
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 /* Fail closed before any BAR0 MMIO read. Only a never-started camera. */
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[0x10/4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_mapped || sc->sc_memsz<0xd128)return ENXIO;
 s2[0]=0x43414d34U;s2[1]=1;s2[2]=19;s2[3]=nitems(fthd_cam4_offsets);
 s2[4]=sc->sc_run110_state;s2[5]=sc->sc_session124;s2[6]=sc->sc_fw_pending;s2[7]=pm;
 for(i=0;i<nitems(fthd_cam4_offsets);i++) {
  s2[8+2*i]=(uint32_t)fthd_cam4_offsets[i];
  s2[9+2*i]=bus_space_read_4(sc->sc_memt,sc->sc_memh,fthd_cam4_offsets[i]);
 }
 return sysctl_rdstruct(oldp,oldlenp,NULL,s2,sizeof(s2));
}

/* CAM5: one explicit S2-link-only replay, never an automatic resume path.
 * Keep the existing fthd_s2_link sequence (including reg97 PCI post writes).
 * No DDR-aperture, PLL/DDR training, ISP, firmware, or capture operations here.
 */
static int
fthd_cam20_guard(struct facetimehd_softc *sc,unsigned int mode)
{
 uint32_t pci[64],pm,v;unsigned int i;
 if(mode!=1 && mode!=2)return EINVAL;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered || sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_active ||
     sc->sc_dma86 || sc->sc_isp_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active || sc->sc_cam5_link_attempted || sc->sc_cam9_attempted)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || (pci[1]&6U)!=6U || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_mapped || sc->sc_memsz<0xd130 || !sc->sc_isp_mapped || sc->sc_ispsz<0x41028)return ENXIO;
 if(!fthd_irq102_fenced(sc,NULL))return EIO;
 if(mode==1) {
  if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=0x12U ||
      bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104U ||
      bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bfU)return EINVAL;
 } else if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=2U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x157014e4U)return EINVAL;
 if(bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004)!=0 ||
     bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004)!=0)return EBUSY;
 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);
 return v==0xffffffffU || (v&0xf0U)?EIO:0;
}

/* Explicit, once-per-boot experiment selection. Selection has no device writes.
 * It identifies an observed signature; it does not prove power-cycle history.
 */
static int
fthd_cam20_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[16]={0};int command,error;unsigned int mode;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413230U;q[1]=1;q[2]=sc->sc_cam20_mode;q[3]=sc->sc_cam20_selected;
  q[4]=sc->sc_cam20_link[0];q[5]=sc->sc_cam20_link[1];q[6]=sc->sc_cam20_link[2];
  q[7]=sc->sc_run110_state;q[8]=sc->sc_session124;q[9]=sc->sc_fw_pending;
  q[10]=sc->sc_cam17_clear_attempted;q[11]=sc->sc_cam17_clear_done;
  q[12]=sc->sc_cam5_link_attempted;q[13]=sc->sc_cam6_ddr_complete;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x43410091 && command!=0x43410092)return EINVAL;
 if(sc->sc_cam20_selected || sc->sc_cam20_mode || sc->sc_cam17_active ||
     sc->sc_cam17_clear_attempted || sc->sc_cam17_attempted)return EALREADY;
 mode=(unsigned int)(command-0x43410090);
 if((error=fthd_cam20_guard(sc,mode))!=0)return error;
 sc->sc_cam20_link[0]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000);
 sc->sc_cam20_link[1]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120);
 sc->sc_cam20_link[2]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124);
 sc->sc_cam20_mode=mode;sc->sc_cam20_selected=1;

 return 0;
}

static int
fthd_cam5_link_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[10],pci[64],pm,d000;unsigned int i;int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43414d35U;q[1]=1;q[2]=sc->sc_cam5_link_attempted;
  q[3]=(uint32_t)sc->sc_cam5_link_error;q[4]=sc->sc_cam5_d000_before;
  q[5]=sc->sc_cam5_d000_after;q[6]=sc->sc_run110_state;
  q[7]=sc->sc_session124;q[8]=sc->sc_fw_pending;q[9]=0;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x4c4e4b35)return EINVAL;
 /* copyin may sleep. Recheck every state condition AFTER it. */
 if(sc->sc_cam5_link_attempted)return EALREADY;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_mapped || sc->sc_memsz<0xd130)return ENXIO;
 d000=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000);
 if(d000==0xffffffffU)return EIO;
 if(sc->sc_cam20_mode==1) {
  if(d000!=0x12U || bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104U ||
      bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bfU)return EIO;
 } else {
  if(sc->sc_cam20_mode!=2)return EINVAL;
  if(d000&0x10U)return EALREADY;
  if(d000!=2U || bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x157014e4U)return EIO;
 }
 sc->sc_cam5_link_attempted=1;sc->sc_cam5_link_error=EIO;
 sc->sc_cam5_d000_before=d000;sc->sc_cam5_d000_after=0xffffffffU;

 error=fthd_s2_link(sc);
 if(!error)sc->sc_cam5_d000_after=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000);
 sc->sc_cam5_link_error=error;

 return error;
}

/* CAM6: explicit process-context PLL/DDR controller replay after CAM5 S2.
 * Same calls/order as flags103 attach, ending BEFORE any DDR-aperture test.
 * Functions use bounded delay/polling and the existing reg97 PCI post writes.
 * Completion is diagnostic; no memory test/readiness claim or camera start.
 */
static int
fthd_cam6_ddr_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[10],pci[64],pm;unsigned int i;int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43414d36U;q[1]=1;q[2]=sc->sc_cam6_ddr_attempted;
  q[3]=sc->sc_cam6_ddr_complete;q[4]=(uint32_t)sc->sc_cam6_ddr_error;
  q[5]=sc->sc_cam6_ddr_stage;q[6]=sc->sc_run110_state;
  q[7]=sc->sc_session124;q[8]=sc->sc_fw_pending;q[9]=0;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x44445236)return EINVAL;
 /* copyin may sleep; all checks are below it. No allocation in this handler. */
 if(sc->sc_cam6_ddr_attempted)return EALREADY;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(!sc->sc_cam5_link_attempted || sc->sc_cam5_link_error)return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_mapped || sc->sc_memsz<0xd130)return ENXIO;
 if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=0x12U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bfU)return EIO;
 sc->sc_cam6_ddr_attempted=1;sc->sc_cam6_ddr_error=EIO;
 sc->sc_cam6_ddr_complete=0;sc->sc_cam6_ddr_stage=0;
 sc->sc_cam6_ddr_stage=1;

 error=fthd_ddr_preinit(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=2;

 error=fthd_ctrl9c_prepare(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=3;

 error=fthd_s2_pll_observe(sc, 1);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=4;

 error=fthd_ddr_pll_initial(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=5;

 error=fthd_ddr_straps(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=6;

 error=fthd_vdl_calibrate(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=7;

 error=fthd_vdl_override(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=8;

 error=fthd_vtt_setup(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=9;

 error=fthd_phy_prepare(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=10;

 error=fthd_ddr_first_command(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=11;

 error=fthd_ddr_config(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=12;

 error=fthd_ddr_modes(sc);

 if(error)goto out;
 sc->sc_cam6_ddr_stage=13;

 error=fthd_ddr_final(sc);

 if(error)goto out;
out:
 sc->sc_cam6_ddr_error=error;sc->sc_cam6_ddr_complete=1;

 return error;
}

/* CAM7: sparse CPU-to-device-DDR pattern test only, after CAM5+CAM6.
 * Existing fthd_ddr31_test: 10 windows x128 bytes, two complementary passes.
 * Destructive to those device DDR locations. No host DMA/PTE publication,
 * firmware transfer, ISP/start or frame capture. No automatic retries.
 */
static int
fthd_cam7_mem_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[10],pci[64],pm;unsigned int i;int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43414d37U;q[1]=1;q[2]=sc->sc_cam7_mem_attempted;
  q[3]=sc->sc_cam7_mem_complete;q[4]=(uint32_t)sc->sc_cam7_mem_error;
  q[5]=sc->sc_run110_state;q[6]=sc->sc_session124;q[7]=sc->sc_fw_pending;
  q[8]=0;q[9]=0;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x4d454d37)return EINVAL;
 /* Recheck after potentially sleeping copyin; no allocation in the test. */
 if(sc->sc_cam7_mem_attempted)return EALREADY;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(!sc->sc_cam5_link_attempted || sc->sc_cam5_link_error ||
     !sc->sc_cam6_ddr_attempted || !sc->sc_cam6_ddr_complete ||
     sc->sc_cam6_ddr_error || sc->sc_cam6_ddr_stage!=13)return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_mapped || sc->sc_memsz<0xd130 || !sc->sc_fw_mapped ||
     sc->sc_fwsz<0xb0b080)return ENXIO;
 if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=0x12U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bfU)return EIO;
 sc->sc_cam7_mem_attempted=1;sc->sc_cam7_mem_complete=0;sc->sc_cam7_mem_error=EIO;

 error=fthd_ddr31_test(sc);
 sc->sc_cam7_mem_error=error;sc->sc_cam7_mem_complete=1;

 return error;
}

/* CAM8: explicit firmware upload/readback only, no power/ISP/start commands.
 * Guard before loading and again after loadfirmware (may sleep). Block video
 * opens and other private writes while active. Original fw_pending/run state
 * is not consumed; this diagnostic is NOT fthd_run110 or recovery completion.
 */
static int
fthd_cam8_fw_guard(struct facetimehd_softc *sc)
{
 uint32_t pci[64],pm,v;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(!sc->sc_cam5_link_attempted || sc->sc_cam5_link_error ||
     !sc->sc_cam6_ddr_complete || sc->sc_cam6_ddr_error || sc->sc_cam6_ddr_stage!=13 ||
     !sc->sc_cam7_mem_complete || sc->sc_cam7_mem_error)return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_mapped || sc->sc_memsz<0xd130 || !sc->sc_fw_mapped ||
     !sc->sc_isp_mapped || sc->sc_ispsz<0x41008)return ENXIO;
 if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=0x12U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bfU)return EIO;
 /* Read only control/status locations already read by the original driver. */

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);

 if(v!=0)return EBUSY;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);

 if(v!=0)return EBUSY;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

 if(v==0xffffffffU || (v&0xf0U))return EBUSY;
 return 0;
}
static int
fthd_cam8_fw_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[12],expected,actual;u_char *data=NULL;
 size_t length=0,rounded,off;int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43414d38U;q[1]=1;q[2]=sc->sc_cam8_fw_attempted;
  q[3]=sc->sc_cam8_fw_complete;q[4]=(uint32_t)sc->sc_cam8_fw_error;
  q[5]=sc->sc_cam8_fw_bytes;q[6]=sc->sc_cam8_fw_verified;q[7]=sc->sc_cam8_fw_stage;
  q[8]=sc->sc_run110_state;q[9]=sc->sc_session124;q[10]=sc->sc_fw_pending;q[11]=sc->sc_cam8_fw_active;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x46575238)return EINVAL;
 if(sc->sc_cam8_fw_attempted || sc->sc_cam8_fw_active)return EALREADY;
 if((error=fthd_cam54_prepare(sc))!=0)return error;
 if((error=fthd_cam8_fw_guard(sc))!=0)return error;
 sc->sc_cam8_fw_attempted=1;sc->sc_cam8_fw_complete=0;sc->sc_cam8_fw_active=1;
 sc->sc_cam8_fw_error=EIO;sc->sc_cam8_fw_bytes=sc->sc_cam8_fw_verified=0;
 sc->sc_cam8_fw_stage=1;

 error=loadfirmware("facetimehd/firmware.bin",&data,&length);

 if(error)goto out;
 if(!data || !length || length>0x800000){error=EINVAL;goto out;}
 rounded=(length+3)&~(size_t)3;
 if((error=fthd_cam8_fw_guard(sc))!=0)goto out;
 if(rounded>sc->sc_fwsz){error=EINVAL;goto out;}
 sc->sc_cam8_fw_bytes=(unsigned int)length;sc->sc_cam8_fw_stage=2;

 for(off=0;off<rounded;off+=4) {
  bus_space_write_4(sc->sc_fwt,sc->sc_fwh,off,fthd_fw_word(data,length,off));
 }
 bus_space_barrier(sc->sc_fwt,sc->sc_fwh,0,rounded,BUS_SPACE_BARRIER_WRITE|BUS_SPACE_BARRIER_READ);
 sc->sc_cam8_fw_stage=3;

 for(off=0;off<rounded;off+=4) {
  expected=fthd_fw_word(data,length,off);
  actual=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,off);
  if(actual!=expected) {
   error=EIO;goto out;
  }
  sc->sc_cam8_fw_verified=(unsigned int)(off+4);
 }
 sc->sc_cam8_fw_stage=4;error=0;
out:
 if(data)free(data,M_DEVBUF,length);
 sc->sc_cam8_fw_error=error;sc->sc_cam8_fw_complete=1;sc->sc_cam8_fw_active=0;

 return error;
}

/* CAM9: existing power92/CMPE then ASPM100, with readback BEFORE and AFTER.
 * Never rewrite the image or issue ISP/start/handshake/host DMA commands.
 * Block video opens/private entry points while loadfirmware/AML may sleep.
 */
static int
fthd_cam9_verify(struct facetimehd_softc *sc,const u_char *data,size_t length,
    const char *phase,unsigned int *verified)
{
 size_t off,rounded=(length+3)&~(size_t)3;uint32_t expected,actual;
 if(rounded>sc->sc_fwsz)return EINVAL;
 *verified=0;

 for(off=0;off<rounded;off+=4) {
  expected=fthd_fw_word(data,length,off);
  actual=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,off);
  if(actual!=expected) {
   return EIO;
  }
  *verified=(unsigned int)(off+4);
 }
 return 0;
}
static int
fthd_cam9_power_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[14];u_char *data=NULL;size_t length=0;int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43414d39U;q[1]=1;q[2]=sc->sc_cam9_attempted;q[3]=sc->sc_cam9_complete;
  q[4]=(uint32_t)sc->sc_cam9_error;q[5]=sc->sc_cam9_stage;q[6]=sc->sc_cam9_bytes;
  q[7]=sc->sc_cam9_preverified;q[8]=sc->sc_cam9_postverified;
  q[9]=sc->sc_run110_state;q[10]=sc->sc_session124;q[11]=sc->sc_fw_pending;
  q[12]=sc->sc_cam9_active;q[13]=0;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x50575239)return EINVAL;
 if(sc->sc_cam9_attempted || sc->sc_cam9_active)return EALREADY;
 if(sc->sc_cam8_fw_active || !sc->sc_cam8_fw_complete || sc->sc_cam8_fw_error ||
     sc->sc_cam8_fw_stage!=4 || !sc->sc_cam8_fw_bytes ||
     sc->sc_cam8_fw_verified<sc->sc_cam8_fw_bytes || sc->sc_aspm100_attempted)return EINVAL;
 if((error=fthd_cam8_fw_guard(sc))!=0)return error;
 sc->sc_cam9_attempted=1;sc->sc_cam9_active=1;sc->sc_cam9_complete=0;
 sc->sc_cam9_error=EIO;sc->sc_cam9_stage=1;
 sc->sc_cam9_bytes=sc->sc_cam9_preverified=sc->sc_cam9_postverified=0;

 error=loadfirmware("facetimehd/firmware.bin",&data,&length);

 if(error)goto out;
 if(!data || !length || length>0x800000 || length!=sc->sc_cam8_fw_bytes){error=EINVAL;goto out;}
 if((error=fthd_cam8_fw_guard(sc))!=0)goto out;
 sc->sc_cam9_bytes=(unsigned int)length;sc->sc_cam9_stage=2;
 error=fthd_cam9_verify(sc,data,length,"BEFORE",&sc->sc_cam9_preverified);
 if(error)goto out;
 sc->sc_cam9_stage=3;

 error=fthd_power92(sc);

 if(error)goto out;
 sc->sc_cam9_stage=4;sc->sc_aspm100_ready=1;

 error=fthd_aspm100(sc);

 if(error)goto out;
 if((error=fthd_cam8_fw_guard(sc))!=0)goto out;
 sc->sc_cam9_stage=5;
 error=fthd_cam9_verify(sc,data,length,"AFTER",&sc->sc_cam9_postverified);
 if(!error)sc->sc_cam9_stage=6;
out:
 if(data)free(data,M_DEVBUF,length);
 sc->sc_cam9_error=error;sc->sc_cam9_complete=1;sc->sc_cam9_active=0;

 return error;
}

/* CAM10: explicit existing ISP preparation, then a separate start/wake probe.
 * No IPC handshake, IRQ enable, DMA mapping/PTE publication, capture or retry.
 * Cached status is available without MMIO after a start attempt, even on error.
 */
static int
fthd_cam10_guard(struct facetimehd_softc *sc)
{
 int error;pcireg_t cmd;
 if(!sc->sc_cam34_status[3] || !sc->sc_cam33_status[2] || !sc->sc_cam32_status[2] || !sc->sc_cam31_status[2] || sc->sc_cam31_status[4] || !sc->sc_cam31_status[10])return EIO;
 if(sc->sc_cam9_active || !sc->sc_cam9_complete || sc->sc_cam9_error ||
     sc->sc_cam9_stage!=6 || !sc->sc_cam9_bytes ||
     sc->sc_cam9_preverified<sc->sc_cam9_bytes ||
     sc->sc_cam9_postverified<sc->sc_cam9_bytes || !sc->sc_aspm100_done)return EINVAL;
 if((error=fthd_cam8_fw_guard(sc))!=0)return error;
 if(sc->sc_ispsz<0xc3020)return ENXIO;
 if((error=fthd_aspm98_check(sc,"CAM10-before-ISP"))!=0)return error;
 if(!fthd_irq102_fenced(sc,&cmd)) {
  return EIO;
 }
 return 0;
}
static int
fthd_cam10_isp_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[16];int command,error,start;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413130U;q[1]=1;q[2]=sc->sc_cam10_prep_attempted;q[3]=sc->sc_cam10_prep_complete;
  q[4]=(uint32_t)sc->sc_cam10_prep_error;q[5]=sc->sc_cam10_start_attempted;
  q[6]=sc->sc_cam10_start_complete;q[7]=(uint32_t)sc->sc_cam10_start_error;
  q[8]=sc->sc_cam10_status;q[9]=sc->sc_cam10_enable;q[10]=sc->sc_isp_started;
  q[11]=sc->sc_run110_state;q[12]=sc->sc_session124;q[13]=sc->sc_fw_pending;
  q[14]=sc->sc_cam10_active;q[15]=sc->sc_cam10_control;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x49535041 && command!=0x49535042)return EINVAL;
 start=command==0x49535042;
 /* Recheck all state after copyin, which may sleep. */
 if(sc->sc_cam10_active)return EBUSY;
 if(sc->sc_cam10_start_attempted || (!start && sc->sc_cam10_prep_attempted))return EALREADY;
 if(start && (!sc->sc_cam10_prep_complete || sc->sc_cam10_prep_error))return EINVAL;
 if(!sc->sc_cam54_status[6] || sc->sc_cam54_status[5])return EBUSY;
 if((error=fthd_cam10_guard(sc))!=0)return error;
 sc->sc_cam10_active=1;
 if(start) {
  sc->sc_cam10_start_attempted=1;sc->sc_cam10_start_error=EIO;

  error=fthd_isp27_start(sc);
 } else {
  sc->sc_cam10_prep_attempted=1;sc->sc_cam10_prep_error=EIO;

  error=fthd_isp26_prepare(sc);
 }
 /* Do not add MMIO accesses after a failed primitive. Retain all mappings.
  * Only after success cache known control/status registers, never IRQ_CLEAR.
  */
 if(!error) {
  sc->sc_cam10_status=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

  sc->sc_cam10_enable=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);

  sc->sc_cam10_control=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);

  if(sc->sc_cam10_status==0xffffffffU || sc->sc_cam10_enable!=0 ||
      sc->sc_cam10_control!=(start?1U:0U) ||
      (start && !(sc->sc_cam10_status&0xf0U)))error=EIO;
 }
 if(start) {sc->sc_cam10_start_error=error;sc->sc_cam10_start_complete=1;}
 else {sc->sc_cam10_prep_error=error;sc->sc_cam10_prep_complete=1;}
 sc->sc_cam10_active=0;

 return error;
}

/* CAM11: one original wake ACK and firmware-parameter snapshot after CAM10.
 * No allocation, layout, firmware reply, IRQ enable, PTE or DMA publication.
 */
static int
fthd_cam11_guard(struct facetimehd_softc *sc)
{
 uint32_t pci[64],pm,v;unsigned int i;pcireg_t cmd;int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(!sc->sc_cam10_start_complete || sc->sc_cam10_start_error ||
     !sc->sc_cam10_start_attempted || sc->sc_cam10_active ||
     !sc->sc_cam10_prep_complete || sc->sc_cam10_prep_error ||
     !(sc->sc_cam10_status&0xf0U) || sc->sc_cam10_enable ||
     sc->sc_cam10_control!=1 || !sc->sc_cam9_complete ||
     sc->sc_cam9_error || sc->sc_cam9_stage!=6 || !sc->sc_aspm100_done)return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || !sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active || sc->sc_cam8_fw_active || sc->sc_cam9_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_isp_mapped || sc->sc_ispsz<0xc3020)return ENXIO;
 if((error=fthd_aspm98_check(sc,"CAM11-before-ACK"))!=0)return error;
 if(!fthd_irq102_fenced(sc,&cmd))return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);

 if(v!=1)return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);

 if(v!=0)return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

 if(v==0xffffffffU || !(v&0xf0U))return EIO;
 return 0;
}
static int
fthd_cam11_params_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[20];int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413131U;q[1]=1;q[2]=sc->sc_cam11_attempted;q[3]=sc->sc_cam11_complete;
  q[4]=(uint32_t)sc->sc_cam11_error;q[5]=sc->sc_cam11_active;q[6]=sc->sc_cam11_read_count;
  q[7]=sc->sc_cam11_raw[0];q[8]=sc->sc_cam11_raw[1];q[9]=sc->sc_cam11_raw[2];
  q[10]=sc->sc_num_channels;q[11]=sc->sc_queue_bytes;q[12]=sc->sc_heap_bytes;
  q[13]=sc->sc_isp_started;q[14]=sc->sc_run110_state;q[15]=sc->sc_session124;
  q[16]=sc->sc_fw_pending;q[17]=sc->sc_cam11_ack_attempted;q[18]=q[19]=0;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x50415242)return EINVAL;
 /* copyin may sleep. Recheck before the one-shot mutation. */
 if(sc->sc_cam11_active)return EBUSY;
 if(sc->sc_cam11_attempted)return EALREADY;
 if((error=fthd_cam11_guard(sc))!=0)return error;
 sc->sc_cam11_attempted=1;sc->sc_cam11_active=1;sc->sc_cam11_error=EIO;
 sc->sc_cam11_read_count=0;sc->sc_cam11_ack_attempted=1;

 error=fthd_isp28_params(sc);
 sc->sc_cam11_error=error;sc->sc_cam11_complete=1;sc->sc_cam11_active=0;

 return error;
}

static int
fthd_cam12_guard(struct facetimehd_softc *sc)
{
 uint32_t pci[64],pm,v;unsigned int i;pcireg_t cmd;int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_cam11_complete || sc->sc_cam11_error || sc->sc_cam11_active ||
     !sc->sc_cam11_ack_attempted || sc->sc_cam11_read_count!=3 ||
     sc->sc_cam11_raw[0]!=sc->sc_num_channels || sc->sc_num_channels>32 ||
     sc->sc_cam11_raw[1]==0xffffffffU ||
     sc->sc_queue_bytes!=sc->sc_cam11_raw[1]+1U ||
     !sc->sc_cam11_raw[2] || sc->sc_cam11_raw[2]>0x400000U ||
     sc->sc_heap_bytes!=(sc->sc_cam11_raw[2]<0x1000U?0x1000U:sc->sc_cam11_raw[2]))return EINVAL;
 if(!sc->sc_fw_mapped)return ENXIO;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(!sc->sc_cam10_start_complete || sc->sc_cam10_start_error ||
     !sc->sc_cam10_start_attempted || sc->sc_cam10_active ||
     !sc->sc_cam10_prep_complete || sc->sc_cam10_prep_error ||
     !(sc->sc_cam10_status&0xf0U) || sc->sc_cam10_enable ||
     sc->sc_cam10_control!=1 || !sc->sc_cam9_complete ||
     sc->sc_cam9_error || sc->sc_cam9_stage!=6 || !sc->sc_aspm100_done)return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || !sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active || sc->sc_cam8_fw_active || sc->sc_cam9_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_isp_mapped || sc->sc_ispsz<0xc3020)return ENXIO;
 if((error=fthd_aspm98_check(sc,"CAM12-before-ARGS"))!=0)return error;
 if(!fthd_irq102_fenced(sc,&cmd))return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);

 if(v!=1)return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);

 if(v!=0)return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

 if(v==0xffffffffU || (v&0xf0U))return EIO;
 return 0;
}
/* CAM12: layout arithmetic, then three argument words/readback only.
 * Never publish the argument address, reply/doorbell, or host DMA mappings.
 */
static int
fthd_cam12_args_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[24];int command,error;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413132U;q[1]=1;q[2]=sc->sc_cam12_attempted;q[3]=sc->sc_cam12_complete;
  q[4]=(uint32_t)sc->sc_cam12_error;q[5]=sc->sc_cam12_active;q[6]=sc->sc_cam12_stage;
  q[7]=sc->sc_num_channels;q[8]=sc->sc_queue_bytes;q[9]=sc->sc_heap_bytes;
  q[10]=(uint32_t)sc->sc_heap_offset;q[11]=(uint32_t)((uint64_t)sc->sc_heap_offset>>32);
  q[12]=(uint32_t)sc->sc_args_offset;q[13]=(uint32_t)((uint64_t)sc->sc_args_offset>>32);
  q[14]=(uint32_t)sc->sc_fwsz;q[15]=(uint32_t)((uint64_t)sc->sc_fwsz>>32);
  q[16]=(uint32_t)sc->sc_cam12_required;q[17]=(uint32_t)(sc->sc_cam12_required>>32);
  q[18]=sc->sc_isp_started;q[19]=sc->sc_run110_state;q[20]=sc->sc_session124;
  q[21]=sc->sc_fw_pending;q[22]=sc->sc_cam12_args_attempted;q[23]=0;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x41524743)return EINVAL;
 if(sc->sc_cam12_active)return EBUSY;
 if(sc->sc_cam12_attempted)return EALREADY;
 if((error=fthd_cam12_guard(sc))!=0)return error;
 sc->sc_cam12_attempted=1;sc->sc_cam12_active=1;sc->sc_cam12_error=EIO;sc->sc_cam12_stage=1;

 error=fthd_isp29_layout(sc);

 if(error)goto out;
 sc->sc_cam12_required=((uint64_t)sc->sc_args_offset+12+0xfff)&~(uint64_t)0xfff;
 sc->sc_cam12_stage=2;sc->sc_cam12_args_attempted=1;

 error=fthd_args32(sc);

 if(!error)sc->sc_cam12_stage=3;
out:
 sc->sc_cam12_error=error;sc->sc_cam12_complete=1;sc->sc_cam12_active=0;

 return error;
}

/* CAM13: original seven-word reply, then a SEPARATE doorbell/response probe.
 * Once an address is published, preserve all mappings even on failure.
 * No table dereference, channel/ring init, IRQ enable, host DMA or capture.
 */
static int
fthd_cam13_guard(struct facetimehd_softc *sc)
{
 uint64_t qend,hstart,astart,need;uint32_t v;unsigned int i;int error;
 if(!sc->sc_cam12_complete || sc->sc_cam12_error || sc->sc_cam12_active ||
     sc->sc_cam12_stage!=3 || !sc->sc_cam12_args_attempted)return EINVAL;
 if((error=fthd_cam12_guard(sc))!=0)return error;
 qend=0x800000ULL+sc->sc_queue_bytes;hstart=(qend+0xfff)&~(uint64_t)0xfff;
 astart=(hstart+sc->sc_heap_bytes+0xfff)&~(uint64_t)0xfff;
 need=(astart+12+0xfff)&~(uint64_t)0xfff;
 if(sc->sc_heap_offset!=hstart || sc->sc_args_offset!=astart ||
     need!=sc->sc_cam12_required || need>0x1000000ULL || need>sc->sc_fwsz ||
     astart>0xffffffffULL || hstart>0xffffffffULL)return EINVAL;
 for(i=0;i<3;i++) {
  bus_space_barrier(sc->sc_fwt,sc->sc_fwh,(bus_size_t)astart+i*4,4,BUS_SPACE_BARRIER_READ);
  v=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,(bus_size_t)astart+i*4);

  if(v!=(i?0U:2U))return EIO;
 }
 return 0;
}
static int
fthd_cam13_reply_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[24];int command,error,bell;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413133U;q[1]=1;q[2]=sc->sc_cam13_reply_attempted;q[3]=sc->sc_cam13_reply_complete;
  q[4]=(uint32_t)sc->sc_cam13_reply_error;q[5]=sc->sc_cam13_reply_count;
  q[6]=sc->sc_cam13_bell_attempted;q[7]=sc->sc_cam13_bell_complete;
  q[8]=(uint32_t)sc->sc_cam13_bell_error;q[9]=sc->sc_cam13_active;
  q[10]=sc->sc_reply_differences;q[11]=sc->sc_cam13_status;q[12]=sc->sc_table_offset;
  q[13]=sc->sc_isp_started;q[14]=sc->sc_run110_state;q[15]=sc->sc_session124;q[16]=sc->sc_fw_pending;
  for(i=0;i<7;i++)q[17+i]=sc->sc_cam13_reply_raw[i];
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x52504c44 && command!=0x42454c44)return EINVAL;
 bell=command==0x42454c44;
 if(sc->sc_cam13_active)return EBUSY;
 if(sc->sc_cam13_bell_attempted || (!bell && sc->sc_cam13_reply_attempted))return EALREADY;
 if(bell && (!sc->sc_cam13_reply_complete || sc->sc_cam13_reply_error ||
     sc->sc_cam13_reply_count!=7 || sc->sc_reply_differences))return EINVAL;
 if((error=fthd_cam13_guard(sc))!=0)return error;
 sc->sc_cam13_active=1;
 if(bell) {
  sc->sc_cam13_bell_attempted=1;sc->sc_cam13_bell_error=EIO;

  error=fthd_second34(sc);
  sc->sc_cam13_bell_error=error;sc->sc_cam13_bell_complete=1;
 } else {
  sc->sc_cam13_reply_attempted=1;sc->sc_cam13_reply_error=EIO;

  error=fthd_reply33(sc);
  if(!error && (sc->sc_reply_differences || sc->sc_cam13_reply_count!=7))error=EIO;
  sc->sc_cam13_reply_error=error;sc->sc_cam13_reply_complete=1;
 }
 sc->sc_cam13_active=0;

 return error;
}

static int
fthd_cam14_guard(struct facetimehd_softc *sc)
{
 uint32_t pci[64],pm,v;unsigned int i;pcireg_t cmd;int error;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_cam13_bell_complete || sc->sc_cam13_bell_error ||
     sc->sc_cam13_active || !sc->sc_cam13_reply_complete ||
     sc->sc_cam13_reply_error || sc->sc_reply_differences ||
     sc->sc_cam13_reply_count!=7 || !(sc->sc_cam13_status&0xf0U) ||
     !sc->sc_cam12_complete || sc->sc_cam12_error || sc->sc_cam12_stage!=3)return EINVAL;
 if(!sc->sc_cam11_complete || sc->sc_cam11_error || sc->sc_cam11_active ||
     !sc->sc_cam11_ack_attempted || sc->sc_cam11_read_count!=3 ||
     sc->sc_cam11_raw[0]!=sc->sc_num_channels || sc->sc_num_channels>32 ||
     sc->sc_cam11_raw[1]==0xffffffffU ||
     sc->sc_queue_bytes!=sc->sc_cam11_raw[1]+1U ||
     !sc->sc_cam11_raw[2] || sc->sc_cam11_raw[2]>0x400000U ||
     sc->sc_heap_bytes!=(sc->sc_cam11_raw[2]<0x1000U?0x1000U:sc->sc_cam11_raw[2]))return EINVAL;
 if(!sc->sc_fw_mapped)return ENXIO;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered ||
     sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(!sc->sc_cam10_start_complete || sc->sc_cam10_start_error ||
     !sc->sc_cam10_start_attempted || sc->sc_cam10_active ||
     !sc->sc_cam10_prep_complete || sc->sc_cam10_prep_error ||
     !(sc->sc_cam10_status&0xf0U) || sc->sc_cam10_enable ||
     sc->sc_cam10_control!=1 || !sc->sc_cam9_complete ||
     sc->sc_cam9_error || sc->sc_cam9_stage!=6 || !sc->sc_aspm100_done)return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_dma86 || !sc->sc_isp_started ||
     sc->sc_stream152_started || sc->sc_irq102_on || sc->sc_probe135_armed ||
     sc->sc_irq136_active || sc->sc_cam8_fw_active || sc->sc_cam9_active)return EBUSY;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || !(pci[1]&2U) || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!sc->sc_isp_mapped || sc->sc_ispsz<0xc3020)return ENXIO;
 if((error=fthd_aspm98_check(sc,"CAM14-before-channels"))!=0)return error;
 if(!fthd_irq102_fenced(sc,&cmd))return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);

 if(v!=1)return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);

 if(v!=0)return EIO;

 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);

 if(v==0xffffffffU || (!(v&0xf0U) && sc->sc_cam14_done<4))return EIO;
 return 0;
}
/* Pure cached range validation before any explicit ring access. */
static int
fthd_cam14_ranges(struct facetimehd_softc *sc)
{
 uint64_t qend,tableend,end[7],start[7],total=0;unsigned int k,j;
 static const unsigned int types[7]={2,0,0,0,1,1,1};
 const struct fthd_channel39 *ch;
 if(!sc->sc_channels_valid || sc->sc_num_channels!=7 ||
     sc->sc_table_offset<0x800000 || (sc->sc_table_offset&3))return EINVAL;
 qend=0x800000ULL+sc->sc_queue_bytes;tableend=(uint64_t)sc->sc_table_offset+7*256;
 if(tableend>qend || tableend>sc->sc_fwsz)return EINVAL;
 for(k=0;k<7;k++) {
  ch=&sc->sc_channels[k];start[k]=ch->offset;end[k]=start[k]+(uint64_t)ch->size*64;
  if(!ch->size || ch->type!=types[k] || ch->source>3 || ch->index ||
      (start[k]&63) || start[k]<0x800000 || end[k]>qend || end[k]>sc->sc_fwsz ||
      (start[k]<tableend && sc->sc_table_offset<end[k]))return EINVAL;
  for(j=0;j<k;j++)if(start[k]<end[j] && start[j]<end[k])return EINVAL;
  total+=ch->size;
 }
 return total<=4096?0:EINVAL;
}
/* CAM14 five ordered one-shot commands: snapshot, validate, rings, magic, snapshot.
 * Only the rings and magic steps write. No IRQ enable, payload or host DMA.
 */
static int
fthd_cam14_channels_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[64]={0},offsets[7],sizes[7];int command,error;
 unsigned int phase,k;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413134U;q[1]=1;q[2]=sc->sc_cam14_done;q[3]=sc->sc_cam14_active;
  q[4]=sc->sc_cam14_phase;q[5]=(uint32_t)sc->sc_cam14_error;
  q[6]=sc->sc_cam14_attempted;q[7]=sc->sc_cam14_complete;q[8]=sc->sc_channels_valid;
  q[9]=sc->sc_table_offset;q[10]=sc->sc_num_channels;q[11]=sc->sc_cam14_magic;
  q[12]=sc->sc_isp_started;q[13]=sc->sc_run110_state;q[14]=sc->sc_session124;q[15]=sc->sc_fw_pending;
  for(k=0;k<5;k++)q[16+k]=(uint32_t)sc->sc_cam14_errors[k];
  for(k=0;k<7;k++) {
   q[21+k*5]=sc->sc_channels[k].offset;q[22+k*5]=sc->sc_channels[k].size;
   q[23+k*5]=sc->sc_channels[k].type;q[24+k*5]=sc->sc_channels[k].source;
   q[25+k*5]=sc->sc_channels[k].index;
  }
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command<0x43480041 || command>0x43480045)return EINVAL;
 phase=(unsigned int)(command-0x43480040);
 if(sc->sc_cam14_active)return EBUSY;
 if(sc->sc_cam14_attempted&(1U<<(phase-1)))return EALREADY;
 if(sc->sc_cam14_error || sc->sc_cam14_done!=phase-1)return EINVAL;
 if((error=fthd_cam14_guard(sc))!=0)return error;
 if(phase>=3 && (error=fthd_cam14_ranges(sc))!=0)return error;
 sc->sc_cam14_active=1;sc->sc_cam14_phase=phase;
 sc->sc_cam14_attempted|=1U<<(phase-1);sc->sc_cam14_error=EIO;

 switch(phase) {
 case 1:error=fthd_channels35(sc);break;
 case 2:error=fthd_channels36(sc);break;
 case 3:
  for(k=0;k<7;k++){offsets[k]=sc->sc_channels[k].offset;sizes[k]=sc->sc_channels[k].size;}
  error=fthd_rings37(sc,offsets,sizes);break;
 case 4:error=fthd_magic38(sc);break;
 case 5:error=fthd_snapshot39(sc);break;
 default:error=EINVAL;break;
 }
 sc->sc_cam14_errors[phase-1]=sc->sc_cam14_error=error;
 sc->sc_cam14_complete|=1U<<(phase-1);
 if(!error)sc->sc_cam14_done=phase;
 sc->sc_cam14_active=0;

 return error;
}

/* CAM15: first SHM plan/preparation/publication, then read-only next request.
 * Never re-zero/free/reuse a published block. No second allocation reply.
 */
static int
fthd_cam15_guard(struct facetimehd_softc *sc,unsigned int phase)
{
 uint64_t begin[7],end[7],qend,tableend,total=0;unsigned int k,j;int error;
 const struct fthd_channel39 *ch;static const unsigned int types[7]={2,0,0,0,1,1,1};
 if(sc->sc_cam14_done!=5 || sc->sc_cam14_error || sc->sc_cam14_active)return EINVAL;
 if((error=fthd_cam14_guard(sc))!=0)return error;
 if(!sc->sc_channels_valid || sc->sc_num_channels!=7)return EINVAL;
 qend=0x800000ULL+sc->sc_queue_bytes;tableend=(uint64_t)sc->sc_table_offset+7*256;
 if(sc->sc_table_offset<0x800000 || (sc->sc_table_offset&3) ||
     tableend>qend || tableend>sc->sc_fwsz)return EINVAL;
 for(k=0;k<7;k++) {
  ch=&sc->sc_channels[k];begin[k]=ch->offset;end[k]=begin[k]+(uint64_t)ch->size*64;
  if(!ch->size || ch->type!=types[k] || ch->source>3 || ch->index>=ch->size ||
      ch->index!=(k==5 && phase==4?1U%ch->size:0U) ||
      (begin[k]&63) || begin[k]<0x800000 || end[k]>qend || end[k]>sc->sc_fwsz ||
      (begin[k]<tableend && sc->sc_table_offset<end[k]))return EINVAL;
  for(j=0;j<k;j++)if(begin[k]<end[j] && begin[j]<end[k])return EINVAL;
  total+=ch->size;
 }
 if(total>4096)return EINVAL;
 if(phase<=3 && (sc->sc_shm_reply_started || sc->sc_shm_published || sc->sc_shm_outstanding))return EBUSY;
 if(phase==4 && (!sc->sc_shm_reply_started || !sc->sc_shm_published || !sc->sc_shm_outstanding))return EINVAL;
 return 0;
}
static int
fthd_cam15_observe(struct facetimehd_softc *sc)
{
 const struct fthd_channel39 *ch=&sc->sc_channels[5];
 uint64_t entry=(uint64_t)ch->offset+(uint64_t)ch->index*64;
 unsigned int sample,j;uint32_t *w;
 /* Ranges already checked by guard. No payload access or second plan. */
 sc->sc_cam15_stable=sc->sc_cam15_ready=0;
 for(sample=0;sample<2;sample++) {
  if(sample)delay(10000);

  bus_space_barrier(sc->sc_fwt,sc->sc_fwh,(bus_size_t)entry,12,BUS_SPACE_BARRIER_READ);
  w=sc->sc_cam15_next[sample];
  for(j=0;j<3;j++)w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,(bus_size_t)entry+j*4);

  if(w[0]==0xffffffffU && w[1]==0xffffffffU && w[2]==0xffffffffU)return EIO;
 }
 sc->sc_cam15_stable=1;
 for(j=0;j<3;j++)if(sc->sc_cam15_next[0][j]!=sc->sc_cam15_next[1][j])sc->sc_cam15_stable=0;
 w=sc->sc_cam15_next[1];
 sc->sc_cam15_ready=sc->sc_cam15_stable && w[0]==0 && w[1]>0 &&
     w[1]<=0x100000U && !(w[1]&3U) && w[2]!=0xffffffffU;

 return 0;
}
static int
fthd_cam15_shm_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[64]={0};int command,error;unsigned int phase,k,j;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413135U;q[1]=1;q[2]=sc->sc_cam15_done;q[3]=sc->sc_cam15_active;
  q[4]=sc->sc_cam15_phase;q[5]=(uint32_t)sc->sc_cam15_error;
  q[6]=sc->sc_cam15_attempted;q[7]=sc->sc_cam15_complete;q[8]=sc->sc_shm_plan_valid;
  q[9]=sc->sc_shm_prepared;q[10]=sc->sc_shm_reply_started;q[11]=sc->sc_shm_published;
  q[12]=sc->sc_shm_outstanding;q[13]=sc->sc_shm_entry;q[14]=sc->sc_shm_request;
  q[15]=sc->sc_shm_tag;q[16]=sc->sc_shm_base;q[17]=sc->sc_shm_payload;q[18]=sc->sc_shm_end;
  q[19]=sc->sc_channels[5].index;q[20]=sc->sc_channels_valid;q[21]=sc->sc_isp_started;
  q[22]=sc->sc_run110_state;q[23]=sc->sc_session124;q[24]=sc->sc_fw_pending;
  for(k=0;k<4;k++)q[25+k]=(uint32_t)sc->sc_cam15_errors[k];
  for(k=0;k<2;k++)for(j=0;j<3;j++)q[29+k*3+j]=sc->sc_cam15_next[k][j];
  q[35]=sc->sc_cam15_stable;q[36]=sc->sc_cam15_ready;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command<0x53480051 || command>0x53480054)return EINVAL;
 phase=(unsigned int)(command-0x53480050);
 if(sc->sc_cam15_active)return EBUSY;
 if(sc->sc_cam15_attempted&(1U<<(phase-1)))return EALREADY;
 if(sc->sc_cam15_error || sc->sc_cam15_done!=phase-1)return EINVAL;
 if((error=fthd_cam15_guard(sc,phase))!=0)return error;
 sc->sc_cam15_active=1;sc->sc_cam15_phase=phase;
 sc->sc_cam15_attempted|=1U<<(phase-1);sc->sc_cam15_error=EIO;

 switch(phase) {
 case 1:error=fthd_shmplan40(sc);break;
 case 2:error=fthd_shmprep41(sc);break;
 case 3:error=fthd_shmreply42(sc);break;
 case 4:error=fthd_cam15_observe(sc);break;
 default:error=EINVAL;break;
 }
 sc->sc_cam15_errors[phase-1]=sc->sc_cam15_error=error;
 sc->sc_cam15_complete|=1U<<(phase-1);
 if(!error)sc->sc_cam15_done=phase;
 sc->sc_cam15_active=0;

 return error;
}

static int
fthd_cam16_guard(struct facetimehd_softc *sc,unsigned int phase)
{
 uint64_t begin[7],end[7],qend,tableend,total=0;unsigned int k,j;int error;
 const struct fthd_channel39 *ch;static const unsigned int types[7]={2,0,0,0,1,1,1};
 if(sc->sc_cam15_done!=4 || sc->sc_cam15_error || sc->sc_cam15_active)return EINVAL;
 if(sc->sc_cam14_done!=5 || sc->sc_cam14_error || sc->sc_cam14_active)return EINVAL;
 if((error=fthd_cam14_guard(sc))!=0)return error;
 if(!sc->sc_channels_valid || sc->sc_num_channels!=7)return EINVAL;
 qend=0x800000ULL+sc->sc_queue_bytes;tableend=(uint64_t)sc->sc_table_offset+7*256;
 if(sc->sc_table_offset<0x800000 || (sc->sc_table_offset&3) ||
     tableend>qend || tableend>sc->sc_fwsz)return EINVAL;
 for(k=0;k<7;k++) {
  ch=&sc->sc_channels[k];begin[k]=ch->offset;end[k]=begin[k]+(uint64_t)ch->size*64;
  if(!ch->size || ch->type!=types[k] || ch->source>3 || ch->index>=ch->size ||
      ch->index!=(k==5?(phase<=2?1U:phase<=5?2U:3U)%ch->size:0U) ||
      (begin[k]&63) || begin[k]<0x800000 || end[k]>qend || end[k]>sc->sc_fwsz ||
      (begin[k]<tableend && sc->sc_table_offset<end[k]))return EINVAL;
  for(j=0;j<k;j++)if(begin[k]<end[j] && begin[j]<end[k])return EINVAL;
  total+=ch->size;
 }
 if(total>4096)return EINVAL;
 if(!sc->sc_shm_reply_started || !sc->sc_shm_published || !sc->sc_shm_outstanding)return EINVAL;
 if(phase==1 && sc->sc_shm_record_count!=0)return EINVAL;
 if(phase>=2) {
  unsigned int count=phase>=5?3:2;const struct fthd_shm_record43 *r;
  if(sc->sc_shm_record_count!=count)return EINVAL;
  for(k=0;k<count;k++) {
   r=&sc->sc_shm_records[k];
   if(!r->reserved || !r->request || r->request>0x100000U || (r->request&3U) ||
       (r->base&0xfffU) || r->base<qend || r->base<(uint64_t)sc->sc_heap_offset+sc->sc_heap_bytes ||
       r->base<(uint64_t)sc->sc_args_offset+12 || (uint64_t)r->payload!=(uint64_t)r->base+64 ||
       (uint64_t)r->end!=(uint64_t)r->payload+r->request || r->end>sc->sc_fwsz || r->end>0x1000000U)return EINVAL;
   if(k && sc->sc_shm_records[k-1].end>r->base)return EINVAL;
   for(j=0;j<k;j++)if(sc->sc_shm_records[j].entry==r->entry)return EINVAL;
   if(k==0 && (r->base!=sc->sc_shm_base || r->payload!=sc->sc_shm_payload || r->end!=sc->sc_shm_end))return EINVAL;
   if((phase==2 && k==1) || (phase==5 && k==2)) {
    if(!r->prepared || r->published)return EINVAL;
   } else if(!r->published)return EINVAL;
  }
 }
 if(phase==4 && !sc->sc_cam16_ready[0])return EINVAL;
 return 0;
}
/* Header-only snapshots of the request following the second/third publication. */
static int
fthd_cam16_observe(struct facetimehd_softc *sc,unsigned int which)
{
 const struct fthd_channel39 *ch=&sc->sc_channels[5];
 uint64_t entry=(uint64_t)ch->offset+(uint64_t)ch->index*64;
 unsigned int sample,j;uint32_t *w;
 sc->sc_cam16_stable[which]=sc->sc_cam16_ready[which]=0;
 for(sample=0;sample<2;sample++) {
  if(sample)delay(10000);

  bus_space_barrier(sc->sc_fwt,sc->sc_fwh,(bus_size_t)entry,12,BUS_SPACE_BARRIER_READ);
  w=sc->sc_cam16_next[which][sample];
  for(j=0;j<3;j++)w[j]=bus_space_read_4(sc->sc_fwt,sc->sc_fwh,(bus_size_t)entry+j*4);

  if(w[0]==0xffffffffU && w[1]==0xffffffffU && w[2]==0xffffffffU)return EIO;
 }
 sc->sc_cam16_stable[which]=1;
 for(j=0;j<3;j++)if(sc->sc_cam16_next[which][0][j]!=sc->sc_cam16_next[which][1][j])sc->sc_cam16_stable[which]=0;
 w=sc->sc_cam16_next[which][1];
 sc->sc_cam16_ready[which]=sc->sc_cam16_stable[which] && w[0]==0 && w[1]>0 &&
     w[1]<=0x100000U && !(w[1]&3U) && w[2]!=0xffffffffU;

 return 0;
}
static int
fthd_cam16_records_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[96]={0};int command,error;unsigned int phase,k,j,sample;
 const struct fthd_shm_record43 *r;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413136U;q[1]=1;q[2]=sc->sc_cam16_done;q[3]=sc->sc_cam16_active;
  q[4]=sc->sc_cam16_phase;q[5]=(uint32_t)sc->sc_cam16_error;
  q[6]=sc->sc_cam16_attempted;q[7]=sc->sc_cam16_complete;q[8]=sc->sc_shm_record_count;
  q[9]=sc->sc_channels[5].index;q[10]=sc->sc_shm_published;q[11]=sc->sc_shm_outstanding;
  q[12]=sc->sc_shm_second_attempted;q[13]=sc->sc_shm_second_reply_started;
  q[14]=sc->sc_shm_third_attempted;q[15]=sc->sc_shm_third_reply_started;
  q[16]=sc->sc_channels_valid;q[17]=sc->sc_isp_started;q[18]=sc->sc_run110_state;
  q[19]=sc->sc_session124;q[20]=sc->sc_fw_pending;
  for(k=0;k<6;k++)q[21+k]=(uint32_t)sc->sc_cam16_errors[k];
  for(k=0;k<3;k++) {
   r=&sc->sc_shm_records[k];q[27+k*9]=r->base;q[28+k*9]=r->payload;q[29+k*9]=r->end;
   q[30+k*9]=r->entry;q[31+k*9]=r->request;q[32+k*9]=r->tag;
   q[33+k*9]=r->reserved;q[34+k*9]=r->prepared;q[35+k*9]=r->published;
  }
  for(k=0;k<2;k++)for(sample=0;sample<2;sample++)for(j=0;j<3;j++)
   q[54+k*6+sample*3+j]=sc->sc_cam16_next[k][sample][j];
  q[66]=sc->sc_cam16_stable[0];q[67]=sc->sc_cam16_ready[0];
  q[68]=sc->sc_cam16_stable[1];q[69]=sc->sc_cam16_ready[1];
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command<0x52430061 || command>0x52430066)return EINVAL;
 phase=(unsigned int)(command-0x52430060);
 if(sc->sc_cam16_active)return EBUSY;
 if(sc->sc_cam16_attempted&(1U<<(phase-1)))return EALREADY;
 if(sc->sc_cam16_error || sc->sc_cam16_done!=phase-1)return EINVAL;
 if((error=fthd_cam16_guard(sc,phase))!=0)return error;
 sc->sc_cam16_active=1;sc->sc_cam16_phase=phase;
 sc->sc_cam16_attempted|=1U<<(phase-1);sc->sc_cam16_error=EIO;

 switch(phase) {
 case 1:error=fthd_shmsecond43(sc);break;
 case 2:error=fthd_shmreply44(sc);break;
 case 3:error=fthd_cam16_observe(sc,0);break;
 case 4:error=fthd_shmthird45(sc);break;
 case 5:error=fthd_shmreply46(sc);break;
 case 6:error=fthd_cam16_observe(sc,1);break;
 default:error=EINVAL;break;
 }
 sc->sc_cam16_errors[phase-1]=sc->sc_cam16_error=error;
 sc->sc_cam16_complete|=1U<<(phase-1);
 if(!error)sc->sc_cam16_done=phase;
 sc->sc_cam16_active=0;

 return error;
}

static int
fthd_cam17_clear87(struct facetimehd_softc *sc)
{
 unsigned int i;
 uint32_t v;
 if (!sc->sc_mapped || sc->sc_memsz < 0xd000 ||
     sc->sc_isp_started || sc->sc_cam17_clear_attempted) {
  return EINVAL;
 }
 sc->sc_cam17_clear_attempted = 1;

 for (i = 0; i < 4096; i++) {
  fthd_reg97_write(sc, 0, sc->sc_memt, sc->sc_memh, 0x9000 + i*4, 0);
 }
 bus_space_barrier(sc->sc_memt, sc->sc_memh, 0x9000, 0x4000,
     BUS_SPACE_BARRIER_WRITE | BUS_SPACE_BARRIER_READ);

 for (i = 0; i < 4096; i++) {
  v = bus_space_read_4(sc->sc_memt, sc->sc_memh, 0x9000 + i*4);
  if (v != 0) {
   return EIO;
  }
 }
 sc->sc_cam17_clear_done = 1;

 return 0;
}
/* A fresh, post-S3 clear is required before ANY recovered ISP start or host PTE.
 * The attach-time flag is historical and cannot certify a retained table.
 */
static int
fthd_cam17_clear_guard(struct facetimehd_softc *sc)
{
 return fthd_cam20_guard(sc,sc->sc_cam20_mode);
}
static int
fthd_cam17_guard(struct facetimehd_softc *sc,unsigned int phase)
{
 uint32_t pci[64],pm,v;unsigned int i;int error;
 if(!sc->sc_cam17_clear_done || sc->sc_cam17_clear_error ||
     sc->sc_cam16_done!=6 || sc->sc_cam16_error || sc->sc_cam16_active)return EINVAL;
 if(phase==1 && !sc->sc_cam16_ready[1])return EINVAL;
 if(!sc->sc_cam4_saved || !sc->sc_run110_registered || sc->sc_dev.dv_cfdata->cf_flags!=103)return ENXIO;
 if(sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_active ||
     !sc->sc_isp_started || sc->sc_stream152_started || sc->sc_probe135_armed || sc->sc_irq136_active)return EBUSY;
 if(phase<=5 && sc->sc_dma86)return EBUSY;
 if(phase==6 && (!sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_s2_map87_done ||
     !sc->sc_dma87_synced || !sc->sc_s2_map87_exposed))return EINVAL;
 if(!sc->sc_fw_mapped || sc->sc_fwsz<0x2000000U || !sc->sc_isp_mapped || sc->sc_ispsz<0xc3020)return ENXIO;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);
 if(pci[0]!=0x157014e4U || (pci[1]&6U)!=6U || pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!fthd_irq102_fenced(sc,NULL))return EIO;
 if((error=fthd_aspm98_check(sc,"CAM17-phase"))!=0)return error;
 if(bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004)!=1U)return EIO;
 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 if(v!=(phase<=3?0U:0xf8U) || sc->sc_irq102_on!=(phase<=3?0:1))return EIO;
 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);if(v==0xffffffffU)return EIO;
 if(!sc->sc_channels_valid || sc->sc_num_channels!=7 || !sc->sc_shm_outstanding)return EINVAL;
 if(sc->sc_shm_record_count!=(phase==1?3U:4U))return EINVAL;
 for(i=0;i<sc->sc_shm_record_count;i++) {
  const struct fthd_shm_record43 *r=&sc->sc_shm_records[i];
  if(!r->reserved || (uint64_t)r->payload!=(uint64_t)r->base+64 ||
      (uint64_t)r->end!=(uint64_t)r->payload+r->request || r->end>sc->sc_fwsz ||
      r->end>0x1000000U || (i && sc->sc_shm_records[i-1].end>r->base))return EINVAL;
  if(phase==2 && i==3){if(!r->prepared || r->published)return EINVAL;}
  else if(!r->published)return EINVAL;
 }
 if(phase<=2 && sc->sc_channels[5].index!=3)return EINVAL;
 if(phase==3 && sc->sc_channels[5].index!=4)return EINVAL;
 return 0;
}
/* Seed only the retained, unpublished host buffers; never device DDR. */
static int
fthd_cam18_seed_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[32]={0};unsigned int i,j;uint8_t *data,seed;int command,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413138U;q[1]=1;q[2]=sc->sc_cam18_seed_attempted;q[3]=sc->sc_cam18_seed_done;
  q[4]=sc->sc_cam18_seed_active;q[5]=(uint32_t)sc->sc_cam18_seed_error;
  q[6]=sc->sc_buf88_returned[0];q[7]=sc->sc_buf88_returned[1];q[8]=0xa5;q[9]=0x5a;
  for(i=0;i<2;i++)for(j=0;j<8;j++)q[10+i*8+j]=sc->sc_cam18_profile[i][j];
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x43410081)return EINVAL;
 if(sc->sc_cam18_seed_active || sc->sc_cam18_seed_attempted)return EALREADY;
 if(sc->sc_cam17_active || sc->sc_cam17_error || sc->sc_cam17_done!=5 ||
     sc->sc_capture88_attempted || sc->sc_buf88_published[0] || sc->sc_buf88_published[1])return EBUSY;
 if((error=fthd_cam17_guard(sc,6))!=0)return error;
 for(i=0;i<2;i++)if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map ||
     !sc->sc_dma86->buf[i].kva)return EINVAL;
 sc->sc_cam18_seed_attempted=sc->sc_cam18_seed_active=1;sc->sc_cam18_seed_error=EIO;
 for(i=0;i<2;i++) {
  seed=i?0x5a:0xa5;data=(uint8_t *)sc->sc_dma86->buf[i].kva;
  bus_dmamap_sync(sc->sc_dmat,sc->sc_dma86->buf[i].map,0,FTHD85_BYTES,BUS_DMASYNC_POSTREAD|BUS_DMASYNC_POSTWRITE);
  memset(data,seed,FTHD85_BYTES);
  fthd_cam18_profile(data,FTHD85_BYTES,seed,sc->sc_cam18_profile[i]);
  if(sc->sc_cam18_profile[i][0]){sc->sc_cam18_seed_active=0;return EIO;}
  bus_dmamap_sync(sc->sc_dmat,sc->sc_dma86->buf[i].map,0,FTHD85_BYTES,BUS_DMASYNC_PREREAD|BUS_DMASYNC_PREWRITE);
  if((error=fthd_cam27_flush(sc,i,0))!=0){sc->sc_cam18_seed_active=0;sc->sc_cam18_seed_error=error;return error;}
 }
 sc->sc_cam18_seed_done=1;sc->sc_cam18_seed_active=0;sc->sc_cam18_seed_error=0;
 return 0;
}

/* Full readback audit of retained PTE plan; no writes, not a translation test. */
static int
fthd_cam19_audit(struct facetimehd_softc *sc,unsigned int stage)
{
 unsigned int i;uint32_t value,expected,cmd;
 if(stage>1 || !sc->sc_dma86 || !sc->sc_s2_map87_done || !sc->sc_mapped || sc->sc_memsz<0xd000)return EINVAL;
 cmd=pci_conf_read(sc->sc_pc,sc->sc_tag,4);sc->sc_cam19_cmd[stage]=cmd;
 if(!fthd_irq102_fenced(sc,NULL) || cmd==0xffffffffU || (cmd&6U)!=6U)return EIO;
 bus_space_barrier(sc->sc_memt,sc->sc_memh,0x9000,0x4000,BUS_SPACE_BARRIER_READ);
 for(i=0;i<4096;i++) {
  expected=fthd_cam26_pte(sc->sc_dma86,i);
  value=bus_space_read_4(sc->sc_memt,sc->sc_memh,0x9000+i*4);
  if(value!=expected){return EIO;}
 }
 sc->sc_cam19_pte_ok[stage]=1;

 return 0;
}
static int
fthd_cam19_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[128]={0};unsigned int i,j;
 if(newp || newlen)return EPERM;
 q[0]=0x43413139U;q[1]=1;q[2]=sc->sc_cam19_active;q[3]=sc->sc_cam19_attempted;
 q[4]=sc->sc_cam19_done;q[5]=(uint32_t)sc->sc_cam19_error;q[6]=sc->sc_cam19_count;
 q[7]=sc->sc_cam19_pte_ok[0];q[8]=sc->sc_cam19_pte_ok[1];q[9]=sc->sc_cam19_cmd[0];q[10]=sc->sc_cam19_cmd[1];
 for(i=0;i<10;i++)for(j=0;j<9;j++)q[16+i*9+j]=sc->sc_cam19_history[i][j];
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}

/* CAM23: each read command performs exactly one device read, with cached
 * admission checks only. No cleanup register writes occur on read failure.
 */
static int
fthd_cam23_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 static const uint32_t s2[]={4,12,20,156,168,0x2444,0x2810,0x2814,0x281c,0x28b0,0x28b4,0x28b8,0x3200,0x3204,0x3208,0x9000,0xd000,0xd120,0xd124};
 static const uint32_t isp[]={0x40004,0x41000,0x41004,0xc3000,0xc3004,0xc3008,0xc300c,0xc3010,0xc3014,0xc301c};
 uint32_t *q,*r,v;unsigned int i,j,index,domain,off;int cmd,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q=sc->sc_cam23_status;memset(q,0,sizeof(sc->sc_cam23_status));
  q[0]=0x43413233U;q[1]=1;q[2]=sc->sc_cam23_prepare_attempted;q[3]=sc->sc_cam23_prepared;
  q[4]=sc->sc_cam23_prepare_active;q[5]=(uint32_t)sc->sc_cam23_prepare_error;
  q[6]=sc->sc_cam23_next;q[7]=sc->sc_cam23_read_active;q[8]=(uint32_t)sc->sc_cam23_read_error;
  q[9]=157;q[10]=sc->sc_start88_published;q[11]=sc->sc_cam17_done;q[12]=(uint32_t)sc->sc_cam17_error;
  q[13]=sc->sc_cam19_count;q[14]=sc->sc_cam20_mode;q[15]=sc->sc_cam19_active;
  for(i=0;i<157;i++)for(j=0;j<4;j++)q[16+i*4+j]=sc->sc_cam23_rows[i][j];
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(sc->sc_cam23_status));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(!sc->sc_run110_registered || !sc->sc_cam20_selected ||
     (sc->sc_cam20_mode!=1 && sc->sc_cam20_mode!=2))return EINVAL;
 if(sc->sc_cam17_active || sc->sc_cam23_prepare_active || sc->sc_cam23_read_active ||
     sc->sc_cam17_error || sc->sc_cam23_prepare_error || sc->sc_cam23_read_error ||
     sc->sc_cam17_done!=5 || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_run110_state!=1 || sc->sc_session124 || !sc->sc_fw_pending ||
     sc->sc_video119_open || sc->sc_video120_active || sc->sc_start88_published)return EBUSY;
 if(cmd==0x4341b100) {
  if(sc->sc_cam23_prepare_attempted || sc->sc_capture88_attempted)return EALREADY;
  if(!sc->sc_cam18_seed_done || sc->sc_cam18_seed_error)return EINVAL;
  if((error=fthd_cam17_guard(sc,6))!=0)return error;
  sc->sc_cam23_prepare_attempted=sc->sc_cam23_prepare_active=sc->sc_cam17_active=1;
  sc->sc_cam23_prepare_error=EIO;sc->sc_cam19_attempted=sc->sc_cam19_active=1;
  sc->sc_cam19_error=EIO;sc->sc_cam19_seed[0]=0xa5;sc->sc_cam19_seed[1]=0x5a;

  error=fthd_cam19_audit(sc,0);
  if(!error){error=fthd_cam23_prepare_hw(sc);}
  sc->sc_cam23_prepare_error=error;sc->sc_cam23_prepare_active=sc->sc_cam17_active=0;
  if(error) {
   sc->sc_cam17_error=sc->sc_cam19_error=error;
   if(sc->sc_irq102_touched && !sc->sc_irq102_disable_attempted)(void)fthd_irq102_disable(sc,"CAM23-prepare-error");
  }

  return error;
 }
 if(cmd<0x4341b000 || cmd>=0x4341b000+157)return EINVAL;
 index=(unsigned int)(cmd-0x4341b000);
 if(!sc->sc_cam23_prepared || !sc->sc_capture88_attempted || !sc->sc_cam19_active ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_s2_map87_done || !sc->sc_dma87_synced ||
     !sc->sc_isp_started || !sc->sc_aspm98_done || !sc->sc_mapped || sc->sc_memsz<0xd130 ||
     !sc->sc_isp_mapped || sc->sc_ispsz<0xc3020)return EINVAL;
 if(index!=sc->sc_cam23_next || sc->sc_cam23_rows[index][0])return EALREADY;
 domain=index<64?1:index<128?2:index<147?3:4;
 off=index<64?index*4:index<128?(index-64)*4:index<147?s2[index-128]:isp[index-147];
 r=sc->sc_cam23_rows[index];r[0]=1;r[1]=domain;r[2]=off;sc->sc_cam23_read_active=1;

 if(domain==1)v=pci_conf_read(sc->sc_pc,sc->sc_tag,off);
 else if(domain==2)v=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,off);
 else if(domain==3){bus_space_barrier(sc->sc_memt,sc->sc_memh,off,4,BUS_SPACE_BARRIER_READ);v=bus_space_read_4(sc->sc_memt,sc->sc_memh,off);}
 else {bus_space_barrier(sc->sc_ispt,sc->sc_isph,off,4,BUS_SPACE_BARRIER_READ);v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,off);}
 r[3]=v;r[0]=2;error=0;
 if((index==0 && v!=0x157014e4U) || (index==1 && (v==0xffffffffU || (v&6U)!=6U)) ||
     (index>=4 && index<10 && v!=sc->sc_cam4_bootbars[index-4]) ||
     (index==64 && v!=0x8c168086U))error=ENXIO;
 if(index==63) {
  uint32_t pci[64];for(i=0;i<64;i++)pci[i]=sc->sc_cam23_rows[i][3];
  v=fthd_cam4_pmcsr(pci);if(v==0xffffffffU || (v&3U))error=ENXIO;
 }
 sc->sc_cam23_read_error=error;sc->sc_cam23_read_active=0;
 if(!error)sc->sc_cam23_next++;
 else sc->sc_cam17_error=sc->sc_cam19_error=error;

 return error;
}
/* CAM25 prepare is one-shot. Full window is host-initialized before CH_START.
 * No PTE is redirected; unused host mappings remain retained and audited.
 */
static int
fthd_cam25_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam25_status,off;unsigned int i,j;int command,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  memset(q,0,sizeof(sc->sc_cam25_status));q[0]=0x43413235U;q[1]=1;
  q[2]=sc->sc_cam25_attempted;q[3]=sc->sc_cam25_ready;q[4]=sc->sc_cam25_armed;q[5]=(uint32_t)sc->sc_cam25_error;
  q[8]=sc->sc_cam25_cursor;q[19]=sc->sc_cam25_progress;
  q[6]=sc->sc_cam25_read_attempted;q[7]=sc->sc_cam25_copied;q[9]=sc->sc_cam25_guard_changed;q[10]=sc->sc_cam25_stable;
  q[11]=0x1401000;q[12]=0x1601000;q[13]=FTHD85_BYTES;q[14]=FTHD25_BEGIN;q[15]=FTHD25_END;
  q[16]=sc->sc_cam20_mode;q[17]=sc->sc_cam19_count;q[18]=1; /* source: local DDR copied by CPU, NOT host DMA */
  for(i=0;i<2;i++)for(j=0;j<8;j++){q[20+i*8+j]=sc->sc_cam25_profile[i][j];q[36+i*8+j]=sc->sc_cam25_hostbefore[i][j];}
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(sc->sc_cam25_status));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=0x4341c100)return EINVAL;
 if(sc->sc_cam25_attempted)return EALREADY;
 if(!sc->sc_cam20_selected || (sc->sc_cam20_mode!=1 && sc->sc_cam20_mode!=2) ||
     sc->sc_cam17_active || sc->sc_cam17_done!=5 || sc->sc_cam17_error ||
     !sc->sc_cam18_seed_done || sc->sc_cam18_seed_error || sc->sc_capture88_attempted ||
     sc->sc_cam23_prepare_attempted || sc->sc_start88_published || sc->sc_worker133 ||
     sc->sc_video119_open || sc->sc_video120_active)return EBUSY;
 if((error=fthd_cam17_guard(sc,6))!=0)return error;
 if((error=fthd_cam25_layout(sc))!=0)return error;
 sc->sc_cam25_attempted=1;sc->sc_cam25_error=EIO;sc->sc_cam17_active=1;

 sc->sc_cam25_progress=1;
 for(off=FTHD25_BEGIN;off<FTHD25_END;off+=4) {
  sc->sc_cam25_cursor=off;

  fthd_write88(sc,off,fthd_cam25_seedword(off));
 }
 sc->sc_cam25_progress=2;
 for(off=FTHD25_BEGIN;off<FTHD25_END;off+=4) {
  sc->sc_cam25_cursor=off;

  if(fthd_read88(sc,off)!=fthd_cam25_seedword(off))goto fail;
 }
 sc->sc_cam25_ready=sc->sc_cam25_armed=1;sc->sc_cam25_error=0;sc->sc_cam17_active=0;
 return 0;
fail:
 sc->sc_cam17_active=0;
 return EIO;
}
/* After STOP7 and source disable: verify guard bytes; CPU-copy DDR into the
 * already POST-synchronized host buffers; verify a second DDR read pass.
 * This does NOT count as successful device-to-host DMA.
 */
static int
fthd_cam25_readout(struct facetimehd_softc *sc)
{
 uint32_t off,value,base;unsigned int i,id,j;uint8_t *dst;
 if(sc->sc_cam25_read_attempted || !sc->sc_cam25_ready || !sc->sc_cam25_armed ||
     sc->sc_cam25_error || !sc->sc_dma86 || !sc->sc_dma86_ready ||
     sc->sc_cam19_count!=2 || sc->sc_stop107_completed!=7 ||
     !sc->sc_irq102_disable_ok || sc->sc_irq102_on ||
     !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1])return EINVAL;
 if(fthd_cam25_layout(sc))return EINVAL;
 sc->sc_cam25_read_attempted=1;sc->sc_cam25_error=EIO;sc->sc_cam25_progress=3;
 for(i=0;i<2;i++) {
  dst=(uint8_t *)sc->sc_dma86->buf[i].kva;if(!dst || !sc->sc_dma86->buf[i].loaded)return EIO;
  fthd_cam18_profile(dst,FTHD85_BYTES,i?0x5a:0xa5,sc->sc_cam25_hostbefore[i]);
  if(sc->sc_cam25_hostbefore[i][0])return EIO;
 }

 sc->sc_cam25_progress=4;
 for(off=FTHD25_BEGIN;off<FTHD25_END;off+=4) {
  sc->sc_cam25_cursor=off;

  value=fthd_read88(sc,off);id=off>=0x1601000U?1:0;base=fthd_cam25_address(sc,id);
  if(off>=base && off<base+FTHD85_BYTES) {
   dst=(uint8_t *)sc->sc_dma86->buf[id].kva;memcpy(dst+(off-base),&value,4);
  } else if(value!=0x7d7d7d7dU)sc->sc_cam25_guard_changed++;
 }
 if(sc->sc_cam25_guard_changed)return EIO;
 sc->sc_cam25_progress=5;
 for(i=0;i<2;i++) {
  dst=(uint8_t *)sc->sc_dma86->buf[i].kva;base=fthd_cam25_address(sc,i);
  for(j=0;j<FTHD85_BYTES;j+=4){sc->sc_cam25_cursor=base+j;value=fthd_read88(sc,base+j);if(memcmp(dst+j,&value,4))return EIO;}
  fthd_cam18_profile(dst,FTHD85_BYTES,i?0x5a:0xa5,sc->sc_cam25_profile[i]);
 }
 sc->sc_cam25_stable=1;
 if(!sc->sc_cam25_profile[0][0] || !sc->sc_cam25_profile[1][0])return EIO;
 sc->sc_cam25_copied=1;sc->sc_cam25_error=0;sc->sc_cam25_progress=6;
 return 0;
}

/* CAM32 host-only observer. No DMA/PCI/BAR/firmware/cache maintenance calls.
 * Volatile loads make each sample a fresh CPU-visible read, not an atomic
 * physical-RAM snapshot. DMA allocations stay retained. Original capture
 * verdict/profiles are never changed. No new exports are created here. */
static int
fthd_cam32_guard(struct facetimehd_softc *sc,struct fthd_dma85_probe *dma)
{
 unsigned int i,j;uint64_t bytes;struct fthd_dma85_buf *b;
 if(!dma || sc->sc_dma86!=dma || !sc->sc_dma86_ready || !sc->sc_cam32_status[2] ||
     !sc->sc_cam17_active || sc->sc_cam17_phase!=6 || sc->sc_stop107_completed!=7 ||
     sc->sc_cam19_count!=10 || !sc->sc_cam32_status[28] || !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
     !sc->sc_start88_completed || sc->sc_cam25_armed || sc->sc_worker133 ||
     sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_active ||
     sc->sc_cam19_seed[0]>255 || sc->sc_cam19_seed[1]>255)return EBUSY;
 for(i=0;i<2;i++) {
  b=&dma->buf[i];
  if(!b->created || !b->allocated || !b->mapped || !b->loaded || !b->map || !b->kva ||
      b->map->dm_nsegs<1 || b->map->dm_nsegs>FTHD85_PAGES)return EIO;
  bytes=0;
  for(j=0;j<(unsigned int)b->map->dm_nsegs;j++) {
   if(!b->map->dm_segs[j].ds_len || b->map->dm_segs[j].ds_len>FTHD85_BYTES)return EIO;
   bytes+=b->map->dm_segs[j].ds_len;
  }
  if(bytes!=FTHD85_BYTES)return EIO;
 }
 return 0;
}
static void
fthd_cam32_profile(const volatile uint8_t *data,uint8_t seed,uint32_t *out)
{
 unsigned int j,changed=0,zero=0,pages=0,page_changed=0;uint8_t v;
 uint32_t first=0xffffffffU,last=0xffffffffU,hash=2166136261U;
 for(j=0;j<FTHD85_BYTES;j++) {
  v=data[j];
  if(v!=seed){changed++;page_changed=1;if(first==0xffffffffU)first=j;last=j;}
  if(!v)zero++;hash=(hash^v)*16777619U;
  if((j&4095U)==4095U){pages+=page_changed;page_changed=0;}
 }
 out[0]=changed;out[1]=FTHD85_BYTES-changed;out[2]=zero;out[3]=pages;
 out[4]=FTHD85_PAGES-pages;out[5]=first;out[6]=last;out[7]=hash;
}
static int
fthd_cam32_wait(struct facetimehd_softc *sc,uint64_t deadline,uint64_t *last)
{
 uint64_t now,remaining;unsigned int i;int error;
 for(i=0;i<64;i++) {
  now=fthd_clock116();if(now<*last)return EIO;*last=now;
  if(now>=deadline)return 0;
  remaining=deadline-now;if(remaining>100000000ULL)remaining=100000000ULL;
  sc->sc_cam32_status[27]++;
  error=tsleep_nsec(&sc->sc_cam32_status[4],PWAIT,"fthd32",remaining);
  KERNEL_ASSERT_LOCKED();
  if(error && error!=EWOULDBLOCK)return error;
 }
 return ETIMEDOUT;
}
static void
fthd_cam32_watch(struct facetimehd_softc *sc,int original_error)
{
 static const unsigned int offsets[]={0,100,1000,5000};
 uint32_t *q=sc->sc_cam32_status,*r;struct fthd_dma85_probe *dma=sc->sc_dma86;
 uint64_t base,last,now,age;unsigned int sample,id;int error;
 KERNEL_ASSERT_LOCKED();
 if(!q[2] || q[4])return;
 q[4]=q[3]=1;q[6]=EIO;q[8]=(uint32_t)original_error;q[17]=1;q[12]=sc->sc_cam19_seed[0];q[13]=sc->sc_cam19_seed[1];
 q[14]=sc->sc_cam18_profile[0][0];q[15]=sc->sc_cam18_profile[1][0];
 base=last=sc->sc_cam32_stop_ns;q[18]=(uint32_t)base;q[19]=(uint32_t)(base>>32);
 if(base>((uint64_t)-1)-5000000000ULL){error=EIO;goto out;}

 for(sample=0;sample<4;sample++) {
  error=fthd_cam32_wait(sc,base+(uint64_t)offsets[sample]*1000000ULL,&last);if(error)goto out;
  /* tsleep drops BKL; validate ownership again before EVERY host read. */
  for(id=0;id<2;id++) {
   error=fthd_cam32_guard(sc,dma);if(error)goto out;
   now=fthd_clock116();if(now<last){error=EIO;goto out;}last=now;age=now-base;
   r=&q[32+(sample*2+id)*20];r[0]=1;r[1]=sample;r[2]=id;r[3]=offsets[sample];
   r[4]=(uint32_t)age;r[5]=(uint32_t)(age>>32);r[8]=q[12+id];
   r[17]=FTHD85_BYTES;r[18]=dma->buf[id].map->dm_nsegs;
   fthd_cam32_profile((const volatile uint8_t *)dma->buf[id].kva,(uint8_t)r[8],&r[9]);
   now=fthd_clock116();if(now<last){error=EIO;goto out;}last=now;age=now-base;
   r[6]=(uint32_t)age;r[7]=(uint32_t)(age>>32);r[0]=2;q[16]++;
   q[25]=(uint32_t)age;q[26]=(uint32_t)(age>>32);
  }
 }
 error=0;q[5]=1;
out:
 q[6]=error;q[3]=0;
}

/* Node47: arm trace level before ISP; cached status never samples hardware. */
static int
fthd_cam33_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam33_status,snap[32];int cmd,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 q[0]=0x43413333U;q[1]=1;q[22]=512;q[26]=sc->sc_cam19_count;
 q[27]=sc->sc_requeue108_returned;q[28]=sc->sc_buf88_returned[0];
 q[29]=sc->sc_buf88_returned[1];q[30]=sc->sc_cam32_status[4];
 if(!newp && !newlen) {
  memcpy(snap,q,sizeof(snap));return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=1 && cmd!=2)return EINVAL;
 if(q[2] || !sc->sc_cam32_status[2] || sc->sc_cam32_status[4] ||
     sc->sc_run110_state!=1 || !sc->sc_fw_pending ||
     sc->sc_dev.dv_cfdata->cf_flags!=103 || sc->sc_isp_started ||
     sc->sc_cam10_prep_attempted || sc->sc_cam17_attempted || sc->sc_dma86 ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_active)return EBUSY;
 q[2]=1;q[3]=(uint32_t)cmd;

 return 0;
}

static int
fthd_cam32_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam32_status,snap[192];int cmd,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 q[0]=0x43413332U;q[1]=1;q[29]=(uint32_t)sc->sc_cam17_error;q[9]=sc->sc_cam17_done;
 q[10]=sc->sc_stop107_completed;q[11]=sc->sc_cam19_count;q[20]=sc->sc_cam31_status[3];
 q[21]=4;q[22]=2;q[23]=FTHD85_BYTES;q[24]=20;q[30]=sc->sc_cam27_mode;q[31]=1;
 if(!newp && !newlen) {
  /* copyout can sleep: return a consistent private cached snapshot. */
  memcpy(snap,q,sizeof(snap));return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=1)return EINVAL;
 if(q[2] || !sc->sc_cam31_status[2] || sc->sc_cam31_status[3]!=0 ||
     sc->sc_cam31_status[4] || !sc->sc_cam31_status[10] || !sc->sc_cam30_done ||
     sc->sc_cam30_status[12] || sc->sc_run110_state!=1 || !sc->sc_fw_pending ||
     sc->sc_dev.dv_cfdata->cf_flags!=103 || sc->sc_isp_started ||
     sc->sc_cam10_prep_attempted || sc->sc_cam10_start_attempted || sc->sc_cam17_attempted ||
     sc->sc_dma86 || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_video119_open || sc->sc_video120_active || sc->sc_cam25_attempted)return EBUSY;
 q[2]=1;q[7]=1;

 return 0;
}

/* CAM34 pairs two successive output buffers in ONE ISP session. One is camera
 * DDR, one the original host-DMA VA. These are NOT copies of the same frame.
 * The immutable export copies are separate from every live DMA allocation.
 */
static int
fthd_cam34_readout(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_cam34_status,off,v,base,local,host;
 uint8_t *dst;unsigned int i,j;int error=EIO;
 KERNEL_ASSERT_LOCKED();
 if(!q[3] || q[4])return EBUSY;
 q[4]=1;q[6]=EIO;q[9]=1;local=q[7];host=local^1U;
 if(local>1 || !sc->sc_cam25_ready || !sc->sc_cam25_armed || sc->sc_cam25_error ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || sc->sc_cam19_count!=2 ||
     sc->sc_requeue108_attempted || sc->sc_single116 || sc->sc_stop107_completed!=7 ||
     !sc->sc_cam19_pte_ok[1] || !sc->sc_irq102_disable_ok || sc->sc_irq102_on ||
     !sc->sc_buf88_returned[0] || !sc->sc_buf88_returned[1] ||
     sc->sc_cam17_phase!=6 || !sc->sc_cam17_active || sc->sc_worker133 ||
     sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_active)goto out;
 if(fthd_cam25_layout(sc))goto out;
 for(i=0;i<2;i++) {
  if(!sc->sc_cam34_copy[i] || !sc->sc_dma86->buf[i].loaded ||
      !sc->sc_dma86->buf[i].mapped || !sc->sc_dma86->buf[i].map ||
      !sc->sc_dma86->buf[i].kva)goto out;
  for(j=0;j<2;j++)if(sc->sc_cam34_copy[i]==(uint8_t *)sc->sc_dma86->buf[j].kva)goto out;
 }
 if(sc->sc_cam34_copy[0]==sc->sc_cam34_copy[1])goto out;
 base=FTHD25_BEGIN+0x1000U+local*0x200000U;
 if(fthd_cam25_address(sc,local)!=base ||
     fthd_cam25_address(sc,host)!=sc->sc_dma86->isp_address[host])goto out;
 for(i=0;i<2;i++) {
  q[12+i]=fthd_cam25_address(sc,i);q[14+i]=sc->sc_dma86->isp_address[i];
  /* Observe host data before any DDR CPU copy, including unused local host RAM. */
  fthd_cam32_profile((const volatile uint8_t *)sc->sc_dma86->buf[i].kva,
      i?0x5a:0xa5,&q[32+i*8]);
 }
 if(q[32+local*8])goto out; /* local output must not have touched its unused host target */
 q[9]=2;
 memcpy(sc->sc_cam34_copy[host],sc->sc_dma86->buf[host].kva,FTHD85_BYTES);
 fthd_cam18_profile(sc->sc_cam34_copy[host],FTHD85_BYTES,host?0x5a:0xa5,&q[64+host*8]);
 if(memcmp(&q[32+host*8],&q[64+host*8],8*sizeof(uint32_t)))goto out;
 q[9]=3;

 dst=sc->sc_cam34_copy[local];
 for(off=FTHD25_BEGIN;off<FTHD25_END;off+=4) {
  q[19]=off;

  v=fthd_read88(sc,off);q[21]++;
  if(off>=base && off<base+FTHD85_BYTES)memcpy(dst+(off-base),&v,4);
  else if(v!=fthd_cam25_seedword(off))q[20]++;
 }
 if(q[20])goto out;
 q[9]=4;
 for(j=0;j<FTHD85_BYTES;j+=4) {
  q[19]=base+j;v=fthd_read88(sc,base+j);q[21]++;
  if(memcmp(dst+j,&v,4))goto out;
 }
 q[9]=5;
 fthd_cam18_profile(dst,FTHD85_BYTES,local?0x5a:0xa5,&q[48]);
 memcpy(&q[64+local*8],&q[48],8*sizeof(uint32_t));
 q[5]=1;q[6]=0;q[9]=6;q[10]=0;
 for(i=0;i<2;i++)if(q[64+i*8])q[10]|=1U<<i;
 q[11]=q[10];

 return q[10]==3?0:EIO;
out:
 q[6]=(uint32_t)error;
 return error;
}
static int
fthd_cam34_export(struct facetimehd_softc *sc,unsigned int id,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam34_status;
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen)return EPERM;
 if(id>1 || !oldlenp)return EINVAL;
 if(!q[5] || q[6] || !(q[10]&(1U<<id)) || !sc->sc_cam34_copy[id] ||
     sc->sc_cam17_active || !sc->sc_irq102_disable_ok || sc->sc_irq102_on)return EBUSY;
 /* Retained immutable host copy; copyout may sleep without changing its lifetime. */
 return sysctl_rdstruct(oldp,oldlenp,NULL,sc->sc_cam34_copy[id],FTHD85_BYTES);
}
static int
fthd_cam34_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam34_status,snap[96];int cmd,error;unsigned int i;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 q[0]=0x43413334U;q[1]=1;q[8]=(uint32_t)sc->sc_cam17_error;
 q[16]=sc->sc_cam20_mode;q[17]=0xa5;q[18]=0x5a;
 q[22]=sc->sc_stop107_completed;q[23]=sc->sc_cam19_count;
 q[24]=sc->sc_cam17_complete;q[25]=sc->sc_cam17_done;q[26]=sc->sc_cam25_armed;
 q[27]=FTHD85_BYTES;q[28]=sc->sc_cam19_pte_ok[1];
 if(!newp && !newlen) {
  memcpy(snap,q,sizeof(snap));return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=0 && cmd!=1)return EINVAL;
 if(q[2] || sc->sc_run110_state!=1 || !sc->sc_fw_pending ||
     sc->sc_dev.dv_cfdata->cf_flags!=103 || !sc->sc_cam30_done || sc->sc_cam30_status[12] ||
     !sc->sc_cam20_selected || (sc->sc_cam20_mode!=1 && sc->sc_cam20_mode!=2) ||
     sc->sc_cam5_link_attempted || sc->sc_isp_started || sc->sc_cam10_prep_attempted ||
     sc->sc_cam17_attempted || sc->sc_dma86 || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_video119_open || sc->sc_video120_active)return EBUSY;
 q[2]=1;q[7]=(unsigned int)cmd;
 /* Never published as DMA. At most two retained immutable copies per boot. */
 for(i=0;i<2;i++) {
  sc->sc_cam34_copy[i]=malloc(FTHD85_BYTES,M_DEVBUF,M_NOWAIT|M_ZERO);
  if(!sc->sc_cam34_copy[i]){q[6]=ENOMEM;return ENOMEM;}
 }
 q[3]=1;

 return 0;
}

#define CAM17_CALL(expr) do { \
 sc->sc_cam17_step++; \
 error=(expr); \
 if(error)goto out; \
} while(0)
static int
fthd_cam17_frames_control(struct facetimehd_softc *sc,void *oldp,
    size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[128]={0};int command,error,cleanup;unsigned int phase,k;
 const struct fthd_shm_record43 *r;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413137U;q[1]=1;q[2]=sc->sc_cam17_done;q[3]=sc->sc_cam17_active;
  q[4]=sc->sc_cam17_phase;q[5]=(uint32_t)sc->sc_cam17_error;
  q[6]=sc->sc_cam17_attempted;q[7]=sc->sc_cam17_complete;
  q[8]=sc->sc_cam17_clear_attempted;q[9]=sc->sc_cam17_clear_done;
  q[10]=sc->sc_shm_record_count;q[11]=sc->sc_channels[5].index;q[12]=sc->sc_channels[1].index;
  q[13]=sc->sc_irq102_on;q[14]=sc->sc_irq102_disable_ok;q[15]=sc->sc_s2_map87_done;
  q[16]=sc->sc_capture88_attempted;q[17]=sc->sc_buf88_returned[0];q[18]=sc->sc_buf88_returned[1];
  q[19]=sc->sc_buf88_nonzero[0];q[20]=sc->sc_buf88_nonzero[1];q[21]=sc->sc_stop107_completed;
  q[22]=fthd_export105_hook!=NULL;q[23]=(uint32_t)sc->sc_cam17_clear_error;
  q[24]=sc->sc_run110_state;q[25]=sc->sc_session124;q[26]=sc->sc_fw_pending;
  q[27]=sc->sc_dma86_ready;q[28]=sc->sc_s2_map87_exposed;
  for(k=0;k<6;k++)q[29+k]=(uint32_t)sc->sc_cam17_errors[k];q[36]=sc->sc_cam17_step;
  for(k=0;k<4;k++) {
   r=&sc->sc_shm_records[k];q[40+k*9]=r->base;q[41+k*9]=r->payload;q[42+k*9]=r->end;
   q[43+k*9]=r->entry;q[44+k*9]=r->request;q[45+k*9]=r->tag;
   q[46+k*9]=r->reserved;q[47+k*9]=r->prepared;q[48+k*9]=r->published;
  }
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(sc->sc_cam17_active)return EBUSY;
 if(command==0x50544331) {
  if(sc->sc_cam17_clear_attempted)return EALREADY;
  if((error=fthd_cam17_clear_guard(sc))!=0)return error;
  sc->sc_cam17_active=1;sc->sc_cam17_clear_error=EIO;

  error=fthd_cam17_clear87(sc);
  if(!error)sc->sc_s2_clear87_done=1;
  sc->sc_cam17_clear_error=error;sc->sc_cam17_active=0;

  return error;
 }
 if(command<0x43410071 || command>0x43410076)return EINVAL;
 phase=(unsigned int)(command-0x43410070);
 if(sc->sc_cam17_attempted&(1U<<(phase-1)))return EALREADY;
 if(sc->sc_cam17_error || sc->sc_cam17_done!=phase-1)return EINVAL;
 if((error=fthd_cam17_guard(sc,phase))!=0)return error;
 if(phase==6 && sc->sc_cam25_attempted && (!sc->sc_cam25_ready || !sc->sc_cam25_armed || sc->sc_cam25_error))return EINVAL;
 if(phase==6 && (!sc->sc_cam18_seed_done || sc->sc_cam18_seed_error ||
     !sc->sc_cam23_prepared || sc->sc_cam23_next!=157 || sc->sc_cam23_prepare_error || sc->sc_cam23_read_error))return EINVAL;
 sc->sc_cam17_active=1;sc->sc_cam17_phase=phase;sc->sc_cam17_step=0;
 sc->sc_cam17_attempted|=1U<<(phase-1);sc->sc_cam17_error=EIO;

 switch(phase) {
 case 1:CAM17_CALL(fthd_shmfourth47(sc));break;
 case 2:CAM17_CALL(fthd_shmreply48(sc));break;
 case 3:
  CAM17_CALL(fthd_irq102_enable(sc));
  CAM17_CALL(fthd_snapshot49(sc));CAM17_CALL(fthd_terminal50(sc));CAM17_CALL(fthd_terminal51(sc));
  CAM17_CALL(fthd_ioprep52(sc));CAM17_CALL(fthd_iostart54(sc));break;
 case 4:
  CAM17_CALL(fthd_cmd55(sc,0));CAM17_CALL(fthd_cmd55(sc,1));
  CAM17_CALL(fthd_chinfo57(sc,1));CAM17_CALL(fthd_calibration58(sc));CAM17_CALL(fthd_setfile59(sc));
  CAM17_CALL(fthd_camconfig61(sc,0));CAM17_CALL(fthd_camconfig61(sc,1));
  CAM17_CALL(fthd_selectcrop63(sc,0));CAM17_CALL(fthd_selectcrop63(sc,1));
  CAM17_CALL(fthd_output65(sc,0));CAM17_CALL(fthd_output65(sc,1));
  for(k=0;k<4;k++)CAM17_CALL(fthd_batch69(sc,k));
  for(k=0;k<4;k++)CAM17_CALL(fthd_batch73(sc,k));
  for(k=0;k<9;k++)CAM17_CALL(fthd_prestart84(sc,k));break;
 case 5:CAM17_CALL(fthd_dma85(sc));CAM17_CALL(fthd_s2_map87(sc));break;
 case 6:
  CAM17_CALL(fthd_capture88(sc));sc->sc_run110_initial=1;
  if(sc->sc_cam25_armed) {
   CAM17_CALL(fthd_stop107(sc));CAM17_CALL(fthd_cam19_audit(sc,1));break;
  }
  CAM17_CALL(fthd_cam19_warmup(sc));
  CAM17_CALL(fthd_stop107(sc));
  sc->sc_cam32_stop_ns=fthd_clock116();sc->sc_cam32_status[28]=1;
  CAM17_CALL(fthd_cam19_audit(sc,1));
  if(sc->sc_cam19_count!=10){error=EIO;goto out;}
  if(sc->sc_stop107_completed!=7 || !sc->sc_buf88_nonzero[0] || !sc->sc_buf88_nonzero[1] ||
      !sc->sc_cam18_profile[0][0] || !sc->sc_cam18_profile[1][0]){error=EIO;goto out;}
  break;
 default:error=EINVAL;goto out;
 }
 error=0;
out:
 if(phase==6 && sc->sc_cam32_status[28])fthd_cam32_watch(sc,error);
 /* Disable only the ISP source protocol; CPU delivery has stayed fenced.
  * No error path frees host DMA or published firmware allocations/PTEs.
  */
 if((error || phase==6) && sc->sc_irq102_touched && !sc->sc_irq102_disable_attempted) {
  cleanup=fthd_irq102_disable(sc,"CAM17-exit");if(!error && cleanup)error=cleanup;
 }
 if(!error && phase==6) {
  if(!sc->sc_irq102_disable_ok || sc->sc_irq102_on)error=EIO;
  else {
   if(sc->sc_cam34_status[3])error=fthd_cam34_readout(sc);
   else {
    if(sc->sc_cam25_armed)error=fthd_cam25_readout(sc);
    if(!error){fthd_snapshot105(sc);if(!fthd_export105_hook)error=ENOMEM;}
   }
  }
 }
 if(phase==6){sc->sc_cam19_error=error;sc->sc_cam19_done=!error;sc->sc_cam19_active=0;}
 sc->sc_cam17_errors[phase-1]=sc->sc_cam17_error=error;
 sc->sc_cam17_complete|=1U<<(phase-1);
 if(!error)sc->sc_cam17_done=phase;
 sc->sc_cam17_active=0;

 return error;
}
#undef CAM17_CALL

/* Selection changes host metadata only: no register, PTE or DMA writes. */
static int
fthd_cam26_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[16]={0};int cmd,error;unsigned int base;
 KERNEL_ASSERT_LOCKED();
 if(!newp && !newlen) {
  q[0]=0x43413236U;q[1]=1;q[2]=sc->sc_cam26_selected;q[3]=sc->sc_cam26_base;
  q[4]=sc->sc_dma85_attempted;q[5]=sc->sc_s2_map87_done;q[6]=sc->sc_cam20_mode;
  q[7]=sc->sc_cam17_done;q[8]=(uint32_t)sc->sc_cam17_error;q[9]=sc->sc_cam19_count;
  q[10]=sc->sc_stop107_completed;q[11]=sc->sc_cam25_armed;
  q[12]=0xc0000000U+sc->sc_cam26_base*4096;
  q[13]=q[12]+1843200;q[14]=900;q[15]=4096;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(oldp || !newp || newlen!=sizeof(cmd))return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd<0 || (cmd!=0 && cmd!=1024 && cmd!=2048))return EINVAL;
 base=(unsigned int)cmd;
 if(sc->sc_dev.dv_cfdata->cf_flags!=103 || !sc->sc_cam20_selected ||
     (sc->sc_cam20_mode!=1 && sc->sc_cam20_mode!=2) ||
     sc->sc_cam26_selected || sc->sc_cam17_attempted || sc->sc_cam17_active ||
     sc->sc_dma85_attempted || sc->sc_dma86 || sc->sc_capture88_attempted ||
     sc->sc_session124 || sc->sc_pending131 || sc->sc_worker133 ||
     sc->sc_video119_open || sc->sc_video120_active || sc->sc_cam25_attempted)
  return EBUSY;
 sc->sc_cam26_base=base;sc->sc_cam26_selected=1;

 return 0;
}

/* New node41 is dispatched before the ISP-start guard; cached scalars only. */
static int
fthd_cam27_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[24]={0};int cmd,error;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413237U;q[1]=1;q[2]=sc->sc_cam27_selected;q[3]=sc->sc_cam27_mode;
  q[4]=(uint32_t)sc->sc_cam27_error;q[5]=sc->sc_cam27_line;q[6]=sc->sc_cam27_features;
  for(i=0;i<2;i++){q[7+i]=sc->sc_cam27_pre[i];q[9+i]=sc->sc_cam27_post[i];
   q[11+i]=sc->sc_cam27_prelines[i];q[13+i]=sc->sc_cam27_postlines[i];q[15+i]=sc->sc_cam27_pending[i];}
  q[17]=sc->sc_cam17_done;q[18]=(uint32_t)sc->sc_cam17_error;q[19]=sc->sc_cam19_count;
  q[20]=sc->sc_stop107_completed;q[21]=sc->sc_cam26_base;q[22]=sc->sc_cam25_armed;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd<0 || cmd>2)return EINVAL;
 if(sc->sc_dev.dv_cfdata->cf_flags!=103 || !sc->sc_cam20_selected ||
     (sc->sc_cam20_mode!=1 && sc->sc_cam20_mode!=2) ||
     !sc->sc_cam26_selected || sc->sc_cam26_base || sc->sc_cam27_selected ||
     sc->sc_cam17_attempted || sc->sc_cam17_active || sc->sc_dma85_attempted ||
     sc->sc_dma86 || sc->sc_capture88_attempted || sc->sc_start88_published ||
     sc->sc_session124 || sc->sc_pending131 || sc->sc_worker133 ||
     sc->sc_video119_open || sc->sc_video120_active || sc->sc_cam25_attempted)return EBUSY;
 if(cmd && (!(curcpu()->ci_feature_flags&(1U<<19)) || curcpu()->ci_cflushsz!=64))return EOPNOTSUPP;
 sc->sc_cam27_features=curcpu()->ci_feature_flags;sc->sc_cam27_line=curcpu()->ci_cflushsz;
 sc->sc_cam27_mode=(unsigned int)cmd;sc->sc_cam27_selected=1;

 return 0;
}

/* CAM28: one optional endpoint DEVCTL2.LTR_EN write before ISP startup.
 * Other control bits are preserved, upper status half written as zero.
 * No port/vendor/MMIO writes and no retry. Node42 read is cached only. */
static int
fthd_cam28_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[16]={0},h,v,target;int cmd,error,cap;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  q[0]=0x43413238U;q[1]=1;q[2]=sc->sc_cam28_attempted;q[3]=sc->sc_cam28_mode;
  q[4]=(uint32_t)sc->sc_cam28_error;q[5]=sc->sc_cam28_writes;
  q[6]=sc->sc_cam28_before;q[7]=sc->sc_cam28_after;q[8]=sc->sc_cam28_target;
  q[9]=sc->sc_cam28_cap2;q[10]=sc->sc_cam28_rootctl2;q[11]=0xac;
  q[12]=sc->sc_cam9_stage;q[13]=sc->sc_cam10_prep_attempted;
  q[14]=sc->sc_cam17_done;q[15]=sc->sc_cam27_mode;
  return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=0 && cmd!=1)return EINVAL;
 if(sc->sc_cam28_attempted || sc->sc_dev.dv_cfdata->cf_flags!=103 ||
     !sc->sc_cam20_selected || (sc->sc_cam20_mode!=1 && sc->sc_cam20_mode!=2) ||
     !sc->sc_cam9_complete || sc->sc_cam9_error || sc->sc_cam9_stage!=6 ||
     !sc->sc_aspm98_done || !sc->sc_aspm100_done || sc->sc_cam9_active ||
     sc->sc_cam10_prep_attempted || sc->sc_cam10_start_attempted || sc->sc_isp_started ||
     sc->sc_cam17_attempted || sc->sc_dma86 || sc->sc_session124 ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open ||
     sc->sc_video120_active || sc->sc_cam27_mode || sc->sc_cam26_base)return EBUSY;
 sc->sc_cam28_attempted=1;sc->sc_cam28_mode=(unsigned int)cmd;sc->sc_cam28_error=EIO;
 if(pci_conf_read(sc->sc_pc,sc->sc_tag,0)!=0x157014e4U ||
     pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0)!=0x8c168086U)goto fail;
 if(!pci_get_capability(sc->sc_pc,sc->sc_tag,0x10,&cap,NULL) || cap!=0xac)goto fail;
 h=pci_conf_read(sc->sc_pc,sc->sc_tag,cap);
 if((h&0xff)!=0x10 || ((h>>16)&15)!=2 || ((h>>20)&15)!=0)goto fail;
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,cap+0x24);sc->sc_cam28_cap2=v;
 if(v==0xffffffffU || !(v&0x800U))goto fail; /* LTR supported */
 if(!pci_get_capability(sc->sc_pc,sc->sc_aspm98_root,0x10,&cap,NULL) || cap!=0x40)goto fail;
 h=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,cap);
 if((h&0xff)!=0x10 || ((h>>16)&15)!=2 || ((h>>20)&15)!=4)goto fail;
 v=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,cap+0x28);sc->sc_cam28_rootctl2=v;
 if(v==0xffffffffU || !(v&0x400U))goto fail; /* parent LTR enabled */
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,0xd4);sc->sc_cam28_before=v;
 if(v==0xffffffffU)goto fail;
 target=v&0xffffU;if(cmd)target|=0x400U;sc->sc_cam28_target=target;
 if(cmd && !(v&0x400U)) {
  sc->sc_cam28_writes=1;
  pci_conf_write(sc->sc_pc,sc->sc_tag,0xd4,target);
 }
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,0xd4);sc->sc_cam28_after=v;
 if(v==0xffffffffU || (v&0xffffU)!=target)goto fail;
 sc->sc_cam28_error=0;

 return 0;
fail:
 return EIO;
}

/* CAM29 preflight ONLY. Never evaluate CMPE or write AML/PCI/MMIO.
 * Whitelist FIELDUNIT metadata before evaluation; no LockRule/Bank/IndexField.
 * AML field evaluation may initialize interpreter operation-region caches. */
static int
fthd_cam29_guard(struct facetimehd_softc *sc)
{
 return acpi_softc && acpi_softc->sc_root && sc->sc_cam4_saved &&
     sc->sc_dev.dv_cfdata->cf_flags==103 && sc->sc_aspm98_done &&
     sc->sc_run110_state==1 && sc->sc_fw_pending && !sc->sc_cam20_selected &&
     !sc->sc_cam5_link_attempted && !sc->sc_cam9_active && !sc->sc_cam17_attempted &&
     !sc->sc_isp_started && !sc->sc_dma86 && !sc->sc_session124 &&
     !sc->sc_worker133 && !sc->sc_pending131 && !sc->sc_video119_open &&
     !sc->sc_video120_active;
}
static int
fthd_cam29_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 static const char *const names[]={
  "\\_SB.PCI0.RP04.CMRA.DPST","\\_SB.PCI0.RP04.PSTA",
  "\\_SB.PCI0.RP04.ASPM","\\_SB.PCI0.RP04.LDIS",
  "\\_SB.PCI0.RP04.LACT","\\GD42","\\GP42",
  "\\_SB.PCI0.RP04.CMRA.S2PM","\\OSYS"};
 static const unsigned int bits[]={608,1312,640,644,669,426,458,0,0};
 static const unsigned int lens[]={2,2,2,1,1,1,1,0,16};
 uint32_t *q=sc->sc_cam29_status,*r,*row,h;struct aml_node *node;struct aml_value *v;
 int cmd,error=EIO;unsigned int i,j,index,space;int64_t value;size_t length;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 q[0]=0x43413239U;q[1]=1;q[2]=sc->sc_cam29_active;q[3]=sc->sc_cam29_mask;
 if(!newp && !newlen)return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(sc->sc_cam29_status));
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=0 && cmd!=1)return EINVAL;index=(unsigned int)cmd;
 if(sc->sc_cam29_active || !fthd_cam29_guard(sc) ||
     sc->sc_cam29_mask!=(index?1U:0U) || (index && q[17]))return EBUSY;
 sc->sc_cam29_mask|=1U<<index;sc->sc_cam29_active=1;q[2]=1;q[3]=sc->sc_cam29_mask;
 r=&q[16+index*224];r[0]=1;r[1]=EIO;error=EIO;
 /* Complete metadata validation of ALL fields before first field IO. */
 for(i=0;i<9;i++) {
  node=aml_searchname(acpi_softc->sc_root,names[i]);
  if(!node || !node->value)goto out;v=node->value;row=&r[8+i*8];row[0]=v->type;
  if(i!=7) {
   if(v->type!=AML_OBJTYPE_FIELDUNIT)goto out;
   row[2]=v->v_field.bitpos;row[3]=v->v_field.bitlen;row[4]=v->v_field.flags;
   if(v->type!=AML_OBJTYPE_FIELDUNIT || v->v_field.type!=AMLOP_FIELD ||
       AML_FIELD_LOCK(v->v_field.flags)!=AML_FIELD_LOCK_OFF ||
       v->v_field.bitpos!=bits[i] || v->v_field.bitlen!=lens[i] ||
       !v->v_field.ref1 || v->v_field.ref1->type!=AML_OBJTYPE_OPREGION)goto out;
   space=v->v_field.ref1->v_opregion.iospace;row[1]=space;
   if(space!=(i<5?2U:i<7?1U:0U))goto out; /* PCI=2, IO=1, memory=0 */
  } else if(v->type!=AML_OBJTYPE_INTEGER)goto out;
  row[7]=1;
 }
 node=aml_searchname(acpi_softc->sc_root,"\\_SB.PCI0.RP04.CMRA.CMPE");
 if(!node || !node->value || node->value->type!=AML_OBJTYPE_METHOD)goto out;
 v=node->value;r[4]=v->v_method.flags;
 if(!v->v_method.start || !v->v_method.end || v->v_method.end<v->v_method.start)goto out;
 length=v->v_method.end-v->v_method.start;r[5]=(uint32_t)length;
 if(length==0 || length>4096 || (v->v_method.flags&15)!=9)goto out;
 h=2166136261U;for(j=0;j<length;j++)h=(h^v->v_method.start[j])*16777619U;r[6]=h;
 for(i=0;i<9;i++) {
  if(!fthd_cam29_guard(sc))goto out;

  if(aml_evalinteger(acpi_softc,acpi_softc->sc_root,names[i],0,NULL,&value))goto out;
  row=&r[8+i*8];row[5]=(uint32_t)value;row[6]=(uint32_t)((uint64_t)value>>32);r[2]=i+1;
 }
 if(!fthd_cam29_guard(sc))goto out;
 for(i=0;i<64;i++) {r[80+i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);r[3]++;}
 for(i=0;i<64;i++) {r[144+i]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,i*4);r[3]++;}
 if(r[80]!=0x157014e4U || r[144]!=0x8c168086U)goto out;
 error=0;
out:
 r[1]=error;sc->sc_cam29_active=0;q[2]=0;q[4]=error;

 return error;
}

/* CAM30: explicit one-shot CMPE-equivalent sequence with bounded polls.
 * No AML method evaluation, no BAR/MMIO access here, no vendor config restore.
 * GPIO ByteAcc RMW follows the validated GPIO/DSDT fields, via acpi_gasio.
 * A failed attempt blocks all further private controls and native opens.
 * q: header32, EP before64/after64, RP before64/after64, bounded journal.
 */
static void
fthd_cam30_event(struct facetimehd_softc *sc,unsigned int code,uint32_t value)
{
 uint32_t *q=sc->sc_cam30_status;unsigned int n=q[9];
 if(n<96){q[288+n*3]=code;q[289+n*3]=value;q[290+n*3]=q[4];q[9]=n+1;}
}
static int
fthd_cam30_gpio(struct facetimehd_softc *sc,unsigned int bit,unsigned int set,int verify)
{
 uint32_t *q=sc->sc_cam30_status;uint8_t before,target,after=0;
 uint64_t base=q[10],addr;int error;
 if((bit!=426 && bit!=458) || set>1 || !base || base>0xff9b)return EINVAL;
 addr=base+(bit>>3);
 error=acpi_gasio(acpi_softc,ACPI_IOREAD,GAS_SYSTEM_IOSPACE,addr,1,1,&before);
 if(error)return EIO;
 target=(before&~(1U<<(bit&7)))|(set<<(bit&7));
 fthd_cam30_event(sc,100+bit,(before<<16)|target);
 q[7]++; /* attempted GPIO writes, including a potentially failing bus operation */
 error=acpi_gasio(acpi_softc,ACPI_IOWRITE,GAS_SYSTEM_IOSPACE,addr,1,1,&target);
 if(error)return EIO;
 error=acpi_gasio(acpi_softc,ACPI_IOREAD,GAS_SYSTEM_IOSPACE,addr,1,1,&after);
 fthd_cam30_event(sc,200+bit,after);
 if(error || (verify && ((after>>(bit&7))&1)!=set))return EIO;
 return 0;
}
static int
fthd_cam30_write(struct facetimehd_softc *sc,int root,unsigned int reg,uint32_t target,uint32_t mask)
{
 uint32_t *q=sc->sc_cam30_status,v;pcitag_t tag=root?sc->sc_aspm98_root:sc->sc_tag;
 q[8]++;fthd_cam30_event(sc,root?2:1,(reg<<16)|(target&0xffff));
 pci_conf_write(sc->sc_pc,tag,reg,target);v=pci_conf_read(sc->sc_pc,tag,reg);
 fthd_cam30_event(sc,root?4:3,v);
 return v==0xffffffffU || (v&mask)!=(target&mask)?EIO:0;
}
static int
fthd_cam30_poll(struct facetimehd_softc *sc,int root,unsigned int reg,uint32_t mask,uint32_t want,unsigned int count,unsigned int us)
{
 uint32_t *q=sc->sc_cam30_status,v;unsigned int i;
 for(i=0;i<count;i++) {
  v=pci_conf_read(sc->sc_pc,root?sc->sc_aspm98_root:sc->sc_tag,reg);q[11]++;
  if(v!=0xffffffffU && (v&mask)==want){fthd_cam30_event(sc,root?6:5,v);return 0;}
  if(v==0xffffffffU && reg!=0)return EIO;
  delay(us);
 }
 fthd_cam30_event(sc,7,v);return ETIMEDOUT;
}
static int
fthd_cam30_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam30_status,*pre=sc->sc_cam29_status,*ep=&q[32],*rp=&q[160];
 struct aml_node *gd,*gp;struct aml_value *v,*w;uint32_t x,target;unsigned int i;
 int cmd,error=EIO,cap;int64_t gpio,osys;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 q[0]=0x43413330U;q[1]=1;q[2]=sc->sc_cam30_active;q[3]=sc->sc_cam30_attempted;q[6]=sc->sc_cam30_done;
 if(!newp && !newlen)return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(sc->sc_cam30_status));
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=0 && cmd!=1)return EINVAL;
 if(sc->sc_cam30_attempted || sc->sc_cam29_active || !fthd_cam29_guard(sc) ||
     sc->sc_cam29_mask!=3 || pre[17] || pre[241] || pre[18]!=9 || pre[242]!=9 ||
     pre[19]!=128 || pre[243]!=128 || pre[20]!=9 || pre[244]!=9 ||
     pre[21]!=366 || pre[245]!=366 || pre[22]!=0xad3da151U || pre[246]!=0xad3da151U)return EBUSY;
 sc->sc_cam30_attempted=sc->sc_cam30_active=1;q[2]=q[3]=1;q[5]=EIO;q[12]=(unsigned int)cmd;error=EIO;
#define CAM30_STEP(n) do {q[4]=(n);fthd_cam30_event(sc,0,(n));} while(0)
#define CAM30_TRY(call) do {error=(call);if(error)goto out;} while(0)
 CAM30_STEP(1);
 /* Check live GPIO metadata AGAIN before any hardware write. No generic field writer. */
 gd=aml_searchname(acpi_softc->sc_root,"\\GD42");gp=aml_searchname(acpi_softc->sc_root,"\\GP42");
 if(!gd || !gp || !gd->value || !gp->value)goto out;
 v=gd->value;w=gp->value;
 if(v->type!=AML_OBJTYPE_FIELDUNIT || w->type!=AML_OBJTYPE_FIELDUNIT ||
     v->v_field.type!=AMLOP_FIELD || w->v_field.type!=AMLOP_FIELD ||
     v->v_field.flags!=1 || w->v_field.flags!=1 || v->v_field.bitpos!=426 ||
     w->v_field.bitpos!=458 || v->v_field.bitlen!=1 || w->v_field.bitlen!=1 ||
     !v->v_field.ref1 || v->v_field.ref1!=w->v_field.ref1 ||
     v->v_field.ref1->type!=AML_OBJTYPE_OPREGION)goto out;
 v=v->v_field.ref1;
 if(v->v_opregion.iospace!=1 || v->v_opregion.iolen!=0x64 ||
     !v->v_opregion.iobase || v->v_opregion.iobase>0xff9b)goto out;
 q[10]=(uint32_t)v->v_opregion.iobase;
 if(aml_evalinteger(acpi_softc,acpi_softc->sc_root,"\\OSYS",0,NULL,&osys) || osys!=0x2710)goto out;
 if(aml_evalinteger(acpi_softc,acpi_softc->sc_root,"\\GD42",0,NULL,&gpio) || gpio!=1)goto out;
 if(aml_evalinteger(acpi_softc,acpi_softc->sc_root,"\\GP42",0,NULL,&gpio) || gpio!=1)goto out;
 for(i=0;i<64;i++){ep[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);rp[i]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,i*4);}
 if(ep[0]!=0x157014e4U || rp[0]!=0x8c168086U || (ep[1]&0xffff)!=0x406 ||
     (rp[1]&0xffff)!=7 || (ep[19]&3) || (rp[41]&3) || !(rp[20]&(1U<<29)) ||
     (rp[20]&0x10) || ep[13]!=0x48 || (ep[18]&0xff)!=1 ||
     (rp[40]&0xff)!=1 || (ep[43]&0xffff)!=0x0010 ||
     (rp[16]&0xffff)!=0x8010)goto out;
 for(i=0;i<6;i++)if(ep[4+i]!=sc->sc_cam4_bootbars[i])goto out;
 if(!pci_get_capability(sc->sc_pc,sc->sc_tag,1,&cap,NULL) || cap!=0x48)goto out;
 if(!pci_get_capability(sc->sc_pc,sc->sc_aspm98_root,1,&cap,NULL) || cap!=0xa0)goto out;
 /* No MSI delivery while the endpoint is cycled; no retry or broad PCI restore. */
 if((ep[22]&(1U<<16)) || (ep[45]&0x8000) || (ep[47]&0x20) || (rp[20]&0x20))goto out;
 CAM30_STEP(2);
 if(!cmd){error=0;goto out;}
 /* Endpoint is idle by guard. Block MEM decoding and bus mastering before D3. */
 CAM30_TRY(fthd_cam30_write(sc,0,4,(ep[1]&0xffffU)&~6U,0xffffU));
 CAM30_STEP(3);
 target=((ep[19]&0xffffU)&~0x8003U)|3U;
 /* PM state may converge after the write: use the bounded poll, not immediate compare. */
 CAM30_TRY(fthd_cam30_write(sc,0,0x4c,target,0));
 CAM30_TRY(fthd_cam30_poll(sc,0,0x4c,3,3,1000,1000));
 CAM30_STEP(4);
 target=((rp[41]&0xffffU)&~0x8003U)|3U;
 CAM30_TRY(fthd_cam30_write(sc,1,0xa4,target,0));
 CAM30_TRY(fthd_cam30_poll(sc,1,0xa4,3,3,1000,1000));
 CAM30_STEP(5);
 target=(rp[20]&0xffffU)&~3U;
 CAM30_TRY(fthd_cam30_write(sc,1,0x50,target,0xffffU));
 CAM30_TRY(fthd_cam30_write(sc,1,0x50,target|0x10U,0xffffU));
 CAM30_TRY(fthd_cam30_poll(sc,1,0x50,1U<<29,0,100,1000));
 CAM30_STEP(6);
 /* GP42 is written while the pin is input; verify its low level only after GD42=0. */
 CAM30_TRY(fthd_cam30_gpio(sc,458,0,0));
 CAM30_TRY(fthd_cam30_gpio(sc,426,0,1));delay(10000);
 q[14]=pci_conf_read(sc->sc_pc,sc->sc_tag,0);q[15]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x50);
 if(aml_evalinteger(acpi_softc,acpi_softc->sc_root,"\\GP42",0,NULL,&gpio) || gpio!=0){error=EIO;goto out;}
 CAM30_STEP(7);
 CAM30_TRY(fthd_cam30_gpio(sc,426,1,1));delay(100000);
 /* Follow CMPE(1): ASPM restored, root D0, LinkDisable cleared, wait DLLLA. */
 CAM30_STEP(8);
 target=(rp[20]&0xffffU)|0x10U;
 CAM30_TRY(fthd_cam30_write(sc,1,0x50,target,0xffffU));
 target=(rp[41]&0xffffU)&~0x8003U;
 CAM30_TRY(fthd_cam30_write(sc,1,0xa4,target,0));
 CAM30_TRY(fthd_cam30_poll(sc,1,0xa4,3,0,1000,1000));
 CAM30_STEP(9);
 CAM30_TRY(fthd_cam30_write(sc,1,0x50,(rp[20]&0xffffU)&~0x10U,0xffffU));
 CAM30_TRY(fthd_cam30_poll(sc,1,0x50,1U<<29,1U<<29,100,10000));
 CAM30_STEP(10);
 CAM30_TRY(fthd_cam30_poll(sc,0,0,0xffffffffU,0x157014e4U,100,1000));
 if((pci_conf_read(sc->sc_pc,sc->sc_tag,0x48)&0xffU)!=1 ||
     (pci_conf_read(sc->sc_pc,sc->sc_tag,0xac)&0xffffU)!=0x0010U){error=EIO;goto out;}
 /* Endpoint may remain in D3hot or reset to D0. Both are transitioned to D0. */
 x=pci_conf_read(sc->sc_pc,sc->sc_tag,0x4c);if(x==0xffffffffU){error=EIO;goto out;}
 CAM30_TRY(fthd_cam30_write(sc,0,0x4c,(ep[19]&0xffffU)&~0x8003U,0));
 CAM30_TRY(fthd_cam30_poll(sc,0,0x4c,3,0,1000,1000));delay(10000);
 CAM30_STEP(11);
 /* Confirm upstream decode routing unchanged before restoring any endpoint BAR. */
 for(i=6;i<=12;i++)if(i!=7 && pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,i*4)!=rp[i]){error=EIO;goto out;}
 if((pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,4)&0xffffU)!=(rp[1]&0xffffU)){error=EIO;goto out;}
 for(i=0;i<3;i++)if(pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x80+i*4)!=rp[32+i]){error=EIO;goto out;}
 if((pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x48)&0xffffU)!=(rp[18]&0xffffU) ||
     (pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x58)&0xffffU)!=(rp[22]&0xffffU)){error=EIO;goto out;}
 /* The actual CAM30 cycle reset root DEVCTL2.LTR_EN. Restore only that
  * saved bit; reject all other control changes. Upper half is zero. */
 x=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x68);
 if(x==0xffffffffU || !(rp[25]&0x800U) ||
     ((x^rp[26])&0xfbffU)){error=EIO;goto out;}
 target=((x&0xffffU)&~0x400U)|(rp[26]&0x400U);
 if((x&0xffffU)!=target)CAM30_TRY(fthd_cam30_write(sc,1,0x68,target,0xffffU));
 CAM30_TRY(fthd_cam30_write(sc,0,4,(ep[1]&0xffffU)&~6U,0xffffU));
 /* Power reset also erased Cache Line Size. Restore its writable low16
  * together with Latency Timer; upper HeaderType/BIST is written as zero. */
 CAM30_TRY(fthd_cam30_write(sc,0,0x0c,ep[3]&0xffffU,0xffffU));
 for(i=0;i<6;i++)CAM30_TRY(fthd_cam30_write(sc,0,0x10+i*4,ep[4+i],0xffffffffU));
 /* These are writable standard PCIe control halves. Upper status halves are zero. */
 CAM30_TRY(fthd_cam30_write(sc,0,0xb4,ep[45]&0xffffU,0xffffU));
 CAM30_TRY(fthd_cam30_write(sc,0,0xbc,ep[47]&0xffffU,0xffffU));
 CAM30_TRY(fthd_cam30_write(sc,0,0xd4,ep[53]&0xffffU,0xffffU));
 /* Validate remaining endpoint low control values; fail instead of guessing vendor bits. */
 if((pci_conf_read(sc->sc_pc,sc->sc_tag,0x58)&0xffff0000U)!=(ep[22]&0xffff0000U) ||
     (pci_conf_read(sc->sc_pc,sc->sc_tag,0x0c)&0xffffU)!=(ep[3]&0xffffU)){error=EIO;goto out;}
 CAM30_TRY(fthd_cam30_write(sc,0,4,ep[1]&0xffffU,0xffffU));
 CAM30_STEP(12);
 if(aml_evalinteger(acpi_softc,acpi_softc->sc_root,"\\GD42",0,NULL,&gpio) || gpio!=1 ||
     aml_evalinteger(acpi_softc,acpi_softc->sc_root,"\\GP42",0,NULL,&gpio) || gpio!=1){error=EIO;goto out;}
 error=0;
out:
 /* Only configuration reads here, even if the endpoint is absent. Never BAR reads. */
 for(i=0;i<64;i++){q[96+i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);q[224+i]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,i*4);}
 q[5]=error;sc->sc_cam30_active=0;q[2]=0;
 if(!error){sc->sc_cam30_done=1;q[6]=1;}

#undef CAM30_STEP
#undef CAM30_TRY
 return error;
}

/* CAM31: selected endpoint Device Control attributes only; no GPIO/MMIO/port
 * writes, no immediate frame DMA, one attempt. Upper Device Status written0.
 * Read node45 is cached only. Selection is before ISP; late check is read-only.
 */
static int
fthd_cam31_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 static const uint32_t masks[]={0,0x800,0x10,0x810};
 uint32_t *q=sc->sc_cam31_status,v,h,target;int cmd,error,cap;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;q[0]=0x43413331U;q[1]=1;
 if(!newp && !newlen)return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(sc->sc_cam31_status));
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd<0 || cmd>3)return EINVAL;
 if(q[2] || sc->sc_run110_state!=1 || !sc->sc_fw_pending ||
     !sc->sc_cam30_done || sc->sc_cam30_status[12]!=0 ||
     sc->sc_dev.dv_cfdata->cf_flags!=103 || !sc->sc_cam20_selected || (sc->sc_cam20_mode!=2 && !(sc->sc_cam34_status[3] && sc->sc_cam20_mode==1)) ||
     !sc->sc_cam9_complete || sc->sc_cam9_error || sc->sc_cam9_stage!=6 || sc->sc_cam9_active ||
     !sc->sc_aspm98_done || !sc->sc_aspm100_done ||
     !sc->sc_cam28_attempted || sc->sc_cam28_error || sc->sc_cam28_mode || sc->sc_cam28_writes ||
     sc->sc_cam10_prep_attempted || sc->sc_cam10_start_attempted || sc->sc_isp_started ||
     sc->sc_cam17_attempted || sc->sc_dma85_attempted || sc->sc_dma86 || sc->sc_session124 ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_active ||
     sc->sc_cam27_mode || sc->sc_cam26_base || sc->sc_cam25_attempted)return EBUSY;
 q[2]=1;q[3]=(uint32_t)cmd;q[4]=EIO;q[9]=masks[cmd];q[20]=sc->sc_cam30_status[12];q[21]=sc->sc_cam9_stage;
 if(pci_conf_read(sc->sc_pc,sc->sc_tag,0)!=0x157014e4U ||
     pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0)!=0x8c168086U)goto fail;
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,4);
 if(v==0xffffffffU || (v&0x406U)!=0x406U)goto fail;
 q[19]=pci_conf_read(sc->sc_pc,sc->sc_tag,0x4c);
 if(q[19]==0xffffffffU || (q[19]&3))goto fail;
 if(!pci_get_capability(sc->sc_pc,sc->sc_tag,0x10,&cap,NULL) || cap!=0xac)goto fail;
 h=pci_conf_read(sc->sc_pc,sc->sc_tag,cap);q[18]=h;
 if((h&0xff)!=0x10 || ((h>>16)&15)!=2 || ((h>>20)&15)!=0)goto fail;
 if(!pci_get_capability(sc->sc_pc,sc->sc_aspm98_root,0x10,&cap,NULL) || cap!=0x40)goto fail;
 h=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,cap);
 if((h&0xff)!=0x10 || ((h>>16)&15)!=2 || ((h>>20)&15)!=4)goto fail;
 q[14]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x48);
 q[15]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x68);
 q[16]=pci_conf_read(sc->sc_pc,sc->sc_aspm98_root,0x50);
 q[17]=pci_conf_read(sc->sc_pc,sc->sc_tag,0xd4);
 if(q[14]==0xffffffffU || q[15]==0xffffffffU || q[16]==0xffffffffU || q[17]==0xffffffffU)goto fail;
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,0xb4);q[6]=v;
 /* This experiment is defined only for the observed baseline2c10. Preserve
  * MPS/MRRS and every other control bit; never replay Device Status. */
 if(v==0xffffffffU || (v&0xffffU)!=0x2c10U)goto fail;
 target=(v&0xffffU)&~masks[cmd];q[8]=target;
 if(cmd) {
  q[5]=1;

  pci_conf_write(sc->sc_pc,sc->sc_tag,0xb4,target);
 }
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,0xb4);q[7]=v;
 if(v==0xffffffffU || (v&0xffffU)!=target)goto fail;
 q[4]=0;q[10]=1;

 return 0;
fail:
 return EIO;
}

/* Last check immediately before CH_START publication, not a rewrite/retry. */
static int
fthd_cam31_late(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_cam31_status,v;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_native54_status[2])return fthd_native54_late(sc);
 if(!q[2] || q[4] || !q[10] || q[12] || !sc->sc_cam30_done || sc->sc_cam30_status[12]!=0)return EBUSY;
 q[12]=1;q[13]=EIO;
 if(pci_conf_read(sc->sc_pc,sc->sc_tag,0)!=0x157014e4U)return EIO;
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,4);
 if(v==0xffffffffU || (v&0x406U)!=0x406U)return EIO;
 v=pci_conf_read(sc->sc_pc,sc->sc_tag,0xb4);q[11]=v;
 if(v==0xffffffffU || (v&0xffffU)!=q[8]) {
  return EIO;
 }
 q[13]=0;

 return 0;
}

/* One explicit, closed-session S3 experiment. The pristine boot image is
 * software state only, never replayed MMIO. Old device-owned allocations are
 * parked without unmap/unload/free. The device object and actual IRQ mutex
 * remain at their original address and are not overwritten.
 */
static void
fthd_recover54_boot(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *boot;
 if(sc->sc_boot54 || !sc->sc_video119_child || !sc->sc_run110_registered ||
     sc->sc_run110_state!=1 || !sc->sc_fw_pending || sc->sc_isp_started ||
     sc->sc_dma86 || sc->sc_video119_open || sc->sc_worker133 || sc->sc_session124)return;
 boot=malloc(sizeof(*boot),M_DEVBUF,M_NOWAIT|M_ZERO);
 if(!boot){return;}
 sc->sc_boot54=boot;
 memcpy(boot,sc,sizeof(*boot));
}

static int
fthd_recover54_hw(struct facetimehd_softc *sc,unsigned int reset)
{
 uint32_t *q=sc->sc_recover54_status,pci[64],pm;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(reset>1 || !sc->sc_cam4_saved || !sc->sc_mapped || sc->sc_memsz<0xd130 ||
     !sc->sc_fw_mapped || sc->sc_fwsz<FTHD88_LIMIT || !sc->sc_isp_mapped || sc->sc_ispsz<0x41008)return ENXIO;
 q[18]++;q[31]=reset;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);q[28]=pci[1];q[29]=pm;q[30]=0;
 if(pci[0]!=0x157014e4U || (pci[1]&0x406U)!=0x406U ||
     pm==0xffffffffU || (pm&3U))return ENXIO;
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i])return ENXIO;
 if(!fthd_irq102_fenced(sc,NULL) || pci_conf_read(sc->sc_pc,sc->sc_tag,0x94)!=0)return EIO;
 q[30]=1;
 q[20]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000);
 q[21]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120);
 q[22]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124);
 if(reset) {
  if(q[20]!=2U || q[21]!=0 || q[22]!=0x157014e4U)return EIO;
 } else if(q[20]!=0x12U || q[21]!=0x1104U || q[22]!=0x5bfU)return EIO;
 q[23]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd108);
 q[24]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd104);
 if(q[23]==0xffffffffU || q[24]==0xffffffffU || (!reset && (q[23]!=8 || q[24]!=12)))return EIO;
 q[25]=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);
 q[26]=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 q[27]=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);
 if(q[25]!=(reset?0U:1U) || q[26] || q[27]==0xffffffffU || (reset && (q[27]&0xf0U)))return EIO;
 return 0;
}

static int
fthd_recover54_idle(struct facetimehd_softc *sc)
{
 if(!sc->sc_boot54 || sc->sc_park54 || !sc->sc_run110_registered ||
     sc->sc_run110_state!=4 || sc->sc_run110_error || sc->sc_worker133 ||
     sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_busy ||
     sc->sc_session124!=1 || !sc->sc_video120_active || !sc->sc_stream122 ||
     !sc->sc_native54_status[5] || sc->sc_native54_status[4] ||
     !sc->sc_native54_status[31] || sc->sc_stop107_completed!=7 ||
     !sc->sc_stop118_requested || !sc->sc_stop118_observed || !sc->sc_stop118_drained ||
     !sc->sc_irq102_disable_ok || sc->sc_irq102_on || sc->sc_irq102_masked ||
     sc->sc_irq136_active || sc->sc_probe135_armed ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_live111 || !sc->sc_queue112_ready ||
     sc->sc_pool145_count || sc->sc_pool145_busy || sc->sc_dq153_busy ||
     sc->sc_mmap151_mode || sc->sc_stream152_started || sc->sc_reopen54_status[2])return EBUSY;
 return 0;
}

/* Internal BKL entry: no user address and no copyin. Both callers validate
 * their external command before reaching this common one-shot arm logic. */
static int
fthd_recover54_arm(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_recover54_status;int error;
 KERNEL_ASSERT_LOCKED();
 q[0]=0x43563534U;q[1]=1;q[2]=sc->sc_boot54!=NULL;q[19]=sizeof(*sc);
 if(q[4] || q[6] || q[7] || q[9])return EALREADY;
 if((error=fthd_recover54_idle(sc))!=0)return error;
 q[4]=1;q[5]=EIO;q[12]=1;
 error=fthd_recover54_hw(sc,0);if(error)goto out;
 q[12]=2;error=fthd_boundary123(sc);if(error)goto out;
 q[32]=1;q[13]=sc->sc_session124;q[14]=sc->sc_queue112_produced;
 q[15]=sc->sc_stop107_completed;q[16]=fthd_cookie124(sc);q[17]=sc->sc_dma86!=NULL;
 q[12]=3;q[3]=1;
out:
 q[5]=(uint32_t)error;

 return error;
}

static int
fthd_recover54_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_recover54_status,snap[64];int cmd,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 q[0]=0x43563534U;q[1]=1;q[2]=sc->sc_boot54!=NULL;q[19]=sizeof(*sc);
 if(!newp && !newlen) {
  memcpy(snap,q,sizeof(snap));snap[10]=sc->sc_park54!=NULL;
  snap[40]=sc->sc_run110_state;snap[41]=(uint32_t)sc->sc_run110_error;
  snap[42]=sc->sc_worker133;snap[43]=sc->sc_video119_open;snap[44]=sc->sc_session124;
  snap[45]=sc->sc_stop107_completed;snap[46]=sc->sc_irq102_disable_ok;
  snap[47]=sc->sc_native54_status[5];snap[48]=sc->sc_cam54_status[6];
  snap[49]=sc->sc_queue112_produced;snap[50]=sc->sc_video120_delivered;
  return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0)return error;
 if(cmd!=1)return EINVAL;
 return fthd_recover54_arm(sc);
}

static int
fthd_recover54_open(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *boot=sc->sc_boot54,*park=NULL;
 uint32_t saved[64],pm_saved[64],*q=sc->sc_recover54_status;
 const size_t begin=__builtin_offsetof(struct facetimehd_softc,sc_dmat);
 const size_t lock=__builtin_offsetof(struct facetimehd_softc,sc_probe135_mtx);
 const size_t after=__builtin_offsetof(struct facetimehd_softc,sc_probe135_mtx)+sizeof(sc->sc_probe135_mtx);
 int error;
 KERNEL_ASSERT_LOCKED();
 if(q[9] || q[6] || q[7])return EALREADY;
 if(!q[3] || q[5] || !q[32])return EBUSY;
 if((error=fthd_recover54_idle(sc))!=0)return error;
 q[6]=q[7]=1;q[8]=EIO;q[12]=4;
 if(!boot || boot->sc_boot54!=boot || boot->sc_run110_state!=1 || !boot->sc_fw_pending ||
     boot->sc_dma86 || boot->sc_live111 || boot->sc_native54_status[2] ||
     sc->sc_video119_child!=boot->sc_video119_child || sc->sc_pc!=boot->sc_pc ||
     sc->sc_tag!=boot->sc_tag || sc->sc_dmat!=boot->sc_dmat ||
     sc->sc_memt!=boot->sc_memt || sc->sc_memh!=boot->sc_memh ||
     sc->sc_memsz!=boot->sc_memsz || sc->sc_fwt!=boot->sc_fwt || sc->sc_fwh!=boot->sc_fwh ||
     sc->sc_fwsz!=boot->sc_fwsz || sc->sc_ispt!=boot->sc_ispt || sc->sc_isph!=boot->sc_isph ||
     sc->sc_ispsz!=boot->sc_ispsz || sc->sc_ih134!=boot->sc_ih134){error=ENXIO;goto out;}
 q[36]=1;error=fthd_recover54_hw(sc,1);if(error)goto out;
 q[12]=5;
 park=malloc(sizeof(*park),M_DEVBUF,M_NOWAIT);
 if(!park){error=ENOMEM;goto out;}
 q[12]=6;error=fthd_recover54_hw(sc,1);if(error)goto out;
 /* The source is fenced; recheck the IRQ-owned flags while preserving the
  * actual initialized mutex. No MMIO/allocation/free occurs under this lock.
  */
 mtx_enter(&sc->sc_probe135_mtx);
 if(sc->sc_irq136_active || sc->sc_probe135_armed) {
  mtx_leave(&sc->sc_probe135_mtx);error=EBUSY;goto out;
 }
 memcpy(park,sc,sizeof(*park));
 q[12]=7;q[9]=q[10]=q[11]=1;q[34]=q[35]=q[37]=1;q[38]=sizeof(*park);
 memcpy(saved,q,sizeof(saved));
 memcpy(pm_saved,sc->sc_pm54_status,sizeof(pm_saved));
 memcpy((char *)sc+begin,(char *)boot+begin,lock-begin);
 memcpy((char *)sc+after,(char *)boot+after,sizeof(*sc)-after);
 sc->sc_boot54=boot;sc->sc_park54=park;
 memcpy(sc->sc_recover54_status,saved,sizeof(saved));
 if(pm_saved[4]) {
  memcpy(sc->sc_pm54_status,pm_saved,sizeof(pm_saved));
  sc->sc_vm157_reclaims=park->sc_vm157_reclaims;sc->sc_vm157_freed=park->sc_vm157_freed;
  sc->sc_vm157_busy=park->sc_vm157_busy;sc->sc_vm157_bytes=park->sc_vm157_bytes;
 }
 mtx_leave(&sc->sc_probe135_mtx);
 /* Retires only immutable CPU export copies through their existing refs.
  * No old DMA map/page/live FIFO allocation is unloaded, unmapped or freed.
  */
 fthd_retire129();
 q=sc->sc_recover54_status;q[12]=8;q[8]=0;q[7]=0;park=NULL;

 return 0;
out:
 if(park)free(park,M_DEVBUF,sizeof(*park));
 q[8]=(uint32_t)error;q[7]=0;

 return error;
}

/* CAM54: commit admission for ONE extra MMAP open after completed session2.
 * Only cached host evidence is read. Retained CPU pages and DMA maps stay pinned.
 * Once committed, failed admission/start is terminal; no counter-reset retry.
 */
/* CAM54: bounded cold epochs3/4 after verified four-copy CPU reclaim.
 * Stage0 only validates closed parent. Stages1/2/3 precede inherited audits.
 * Retained firmware/DMA never freed; no recovery provenance is fabricated.
 */
static int
fthd_cold54_tail(struct facetimehd_softc *sc,unsigned int stage)
{
 uint32_t *m=sc->sc_mmap54_status,*q=&sc->sc_repeat54_status[32];
 unsigned int parent = sc->sc_session124, i, j;
 const unsigned int last = sc->sc_read_mmap_parent;
 const unsigned int mm = parent - sc->sc_read_epochs;
 const int after_read = last && last < parent;
 const unsigned int retired = (mm & 1U) ? 2 : 0;
 int error = EBUSY;
 const int triple = mm == 2 && sc->sc_pool145_triple_reclaimed;
 const unsigned int batch = triple ? 3 : 4;
 const unsigned int reclaims = triple ? 2 : mm / 2;
 /*
  * META54 reason 2 selects read(2) or read readiness on a new fd.
  * At stages 2 and 3 a blocking reader can already own the FIFO.
  * The completed MMAP session must still pass all prior DMA, STOP,
  * history and generation checks. Never infer read mode from busy.
  */
 const int read_next = (stage == 2 || stage == 3) &&
     sc->sc_meta54_status[2] == 3 && sc->sc_meta54_status[12] == 2 &&
     !m[2] && m[50] == 1 && m[55] == parent;
 KERNEL_ASSERT_LOCKED();
 /* The first pair has no earlier VM reclaim. Check the empty ledger
  * explicitly, then use the normal STOP, queue and serial checks. */
 const int first_pair = mm == 1 && sc->sc_read_prefix &&
     sc->sc_read_prefix == sc->sc_read_epochs && !last &&
     sc->sc_meta54_status[12] == 1;
 if (sc->sc_read_epochs >= parent || (mm < 2 && !first_pair))
  goto out;
 if (first_pair && (q[2] || q[13] || sc->sc_vm157_reclaims ||
     sc->sc_vm157_freed || sc->sc_vm157_bytes || sc->sc_pool145_triple_reclaimed))
  goto out;
 if (last) {
  if (last < mm || last > parent || (stage == 0 && !after_read))
   goto out;
  if (sc->sc_meta54_status[12] == 1) {
   /* Returning from read to a freshly queued MMAP pair. */
   if (!after_read || (stage >= 2 && (sc->sc_meta54_status[2] != 3 ||
       !m[2] || sc->sc_pool145_count != 2 || !fthd_pool145_ordered(sc))))
    goto out;
  } else if (sc->sc_meta54_status[12] != 2 || (stage >= 2 && !read_next))
   goto out;
 }
 if (after_read && (!sc->sc_video120_delivered ||
     sc->sc_video120_delivered > sc->sc_queue112_produced ||
     !sc->sc_queue112_ready || !sc->sc_restart124_attempted))
  goto out;
 if (read_next) {
  if (!sc->sc_video119_open || !sc->sc_queue112_ready ||
      sc->sc_pool145_count || sc->sc_pool146_exposed ||
      sc->sc_mmap151_mode || sc->sc_stream152_started ||
      sc->sc_stream152_stopping || sc->sc_queue147_count ||
      sc->sc_queue147_mask || sc->sc_done149_count ||
      sc->sc_done149_mask || sc->sc_mmap151_error ||
      sc->sc_mmap154_error || (!after_read && sc->sc_video120_delivered) ||
      (stage == 2 ? !sc->sc_boundary123_probe :
      (sc->sc_boundary123_probe || !sc->sc_hide124_tail)))
   goto out;
  for (i = 0; i < 4; i++)
   if (sc->sc_pool145[i] != NULL)
    goto out;
 }
 if(stage>3)return EINVAL;
 if(parent<2||parent>=FTHD131_SESSIONS||sc->sc_recover54_status[3]||sc->sc_recover54_status[9]||
     sc->sc_park54||sc->sc_pm54_status[2]||sc->sc_repeat54_status[2]||
     (!first_pair && (q[0]!=0x43433534U||q[1]!=1||q[2]!=1||q[3]||q[4]!=1||q[5]!=batch||q[6]||q[7]!=batch||q[8]!=batch*FTHD85_BYTES||
     q[9]==0xffffffffU||q[10]!=q[9]+1||q[11]==0xffffffffU||q[12]!=q[11]+1||
     sc->sc_vm157_reclaims!=reclaims||sc->sc_vm157_freed!=batch*reclaims||
     sc->sc_vm157_bytes!=(uint64_t)batch*reclaims*FTHD85_BYTES||q[13]!=(mm&~1U)))||
     sc->sc_run110_error||!sc->sc_run110_registered||!sc->sc_video119_child||
     !sc->sc_dma86||!sc->sc_dma86_ready||!sc->sc_live111||
     sc->sc_pool145_busy||sc->sc_dq153_busy||(sc->sc_video120_busy && !read_next)||
     sc->sc_pool146_retired_count!=retired||sc->sc_stop107_completed!=7||
     !sc->sc_stop118_requested||!sc->sc_stop118_observed||!sc->sc_stop118_drained||
     !sc->sc_irq102_disable_ok||sc->sc_irq102_on||sc->sc_irq102_masked||
     #ifdef FTHD_SHORT63
     !sc->sc_run110_initial || sc->sc_buf88_published[0]!=1 || sc->sc_buf88_published[1]!=1 ||
     sc->sc_buf88_returned[0]!=1 || sc->sc_buf88_returned[1]!=1 ||
     (uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_stop118_cutoff ||
#else
     !sc->sc_submit116[0]||!sc->sc_submit116[1]||
#endif
     sc->sc_submit116[0]!=sc->sc_done116[0]||sc->sc_submit116[1]!=sc->sc_done116[1]||
     (uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned||
     (uint64_t)sc->sc_requeue108_returned+2!=sc->sc_queue112_produced)goto out;
 for(i=0;i<4;i++) {
  if(i>=retired){if(sc->sc_retired_serial[i])goto out;}
  else {
   if(!sc->sc_retired_serial[i])goto out;
   for(j=0;j<i;j++)if(sc->sc_retired_serial[i]==sc->sc_retired_serial[j])goto out;
  }
 }
 if(stage==0) {
  if (after_read) {
   /* Validate the previous read restart, not stale DQBUF counters.
    * The worker and DMA epochs still follow the actual session. */
   const uint32_t *r = sc->sc_reopen54_status;
   if (sc->sc_run110_state != 4 || sc->sc_video119_open ||
       sc->sc_worker133 || sc->sc_pending131 || sc->sc_pool145_count ||
       sc->sc_pool146_exposed || sc->sc_mmap151_mode ||
       sc->sc_stream152_started || sc->sc_stream152_stopping ||
       sc->sc_queue147_count || sc->sc_queue147_mask ||
       sc->sc_done149_count || sc->sc_done149_mask ||
       sc->sc_mmap151_error || sc->sc_mmap154_error ||
       m[2] || m[11] != parent - 1 || m[14] != retired ||
       m[50] != 1 || m[51] != 3 || m[52] ||
       m[55] != parent - 1 || m[56] != retired ||
       r[2] != 1 || r[3] != 3 || r[4] || r[5] != 1 ||
       r[6] != 3 || r[7] != parent - 1 || r[8] != parent)
    goto out;
  } else if((!(mm&1U) && sc->sc_dq153_generation!=q[12]) ||
      (mm>=3 && (m[55]!=parent-1 || m[56]!=((mm-1)&1U?2U:0U))) ||
      sc->sc_run110_state!=4||sc->sc_video119_open||sc->sc_worker133||sc->sc_pending131||
      sc->sc_pool145_count||sc->sc_pool146_exposed||sc->sc_mmap151_mode||
      sc->sc_stream152_started||sc->sc_stream152_stopping||sc->sc_queue147_count||sc->sc_queue147_mask||
      sc->sc_done149_count||sc->sc_done149_mask||sc->sc_mmap151_error||sc->sc_mmap154_error||
      sc->sc_mmap151_zeroed||!sc->sc_dq153_completed||
      sc->sc_dq153_completed>sc->sc_mmap151_published||sc->sc_mmap151_published>sc->sc_mmap151_source||
      sc->sc_mmap151_source!=sc->sc_queue112_produced||
      m[2]!=1||m[3]||m[4]!=1||m[5]!=2||m[6]||m[7]!=3||m[8]!=1||m[9]||m[10]!=1||
      m[11]!=parent-1||m[14]!=(triple || (mm&1U) ? 0 : 2)||m[50]!=1||m[51]!=3||m[52]||
      m[57]!=1||m[58]!=1||m[59])goto out;
  for(i=0;i<4;i++)if(sc->sc_pool145[i])goto out;
 } else {
  if(m[50]!=1||m[51]!=stage-1||m[52]||m[55]!=parent||m[56]!=retired||
      m[53]!=sc->sc_queue112_produced||!m[54]||m[54]>m[53]||m[14]!=retired||
      (after_read && m[54]!=sc->sc_video120_delivered))goto out;
  if(stage==1) {
   if(sc->sc_run110_state!=4||sc->sc_video119_open||sc->sc_worker133||sc->sc_pending131||sc->sc_pool145_count)goto out;
  } else if(!sc->sc_video119_open||
      (!read_next && (triple ? !fthd_pool145_ordered(sc) : sc->sc_pool145_count!=2))||
      (stage==2?(sc->sc_run110_state!=4||sc->sc_worker133||sc->sc_pending131):
       (sc->sc_run110_state!=2||!sc->sc_worker133||sc->sc_pending131!=parent+1)))goto out;
 }
 error=0;
out:
 if(stage && m[50]){m[51]=stage;m[52]=(uint32_t)error;}

 return error;
}
static int
fthd_cold54_next(struct facetimehd_softc *sc)
{
 uint32_t *m=sc->sc_mmap54_status;unsigned int parent=sc->sc_session124;int error;
 KERNEL_ASSERT_LOCKED();
 if((error=fthd_cold54_tail(sc,0))!=0)return error;
 uint32_t source = sc->sc_queue112_produced;
 uint32_t consumed = sc->sc_read_mmap_parent ?
     sc->sc_video120_delivered : sc->sc_dq153_completed;
 if (!sc->sc_read_mmap_parent && sc->sc_meta54_status[12] == 2)
  sc->sc_read_mmap_parent = parent;
 memset(m,0,64*sizeof(*m));m[11]=parent;m[14]=sc->sc_pool146_retired_count;
 m[50]=1;m[53]=source;m[54]=consumed;m[55]=parent;m[56]=m[14];
 memset(sc->sc_reopen54_status,0,sizeof(sc->sc_reopen54_status));
 return 0;
}

static int
fthd_mmap54_next(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_mmap54_status,*r=sc->sc_reopen54_status,*g=sc->sc_recover54_status;
 uint32_t produced,cookie;unsigned int i,parent=sc->sc_session124,retired;
 KERNEL_ASSERT_LOCKED();
 if(!g[9] && q[50])return fthd_cold54_next(sc);
 if(parent<2 || parent>3)return EOPNOTSUPP;
 retired=parent==2?2:0;
 if(q[11]!=parent-1 || q[2]!=1 || q[3] || q[4]!=1 || q[5]!=2 || q[6] || q[7]!=3 ||
     q[8]!=1 || q[9] || q[10]!=1 || q[14]!=(parent==2?0:2) ||
     r[2]!=1 || r[3]!=3 || r[4] || r[5]!=1 || r[6]!=3 ||
     g[51]!=3 || g[52] || g[53]!=3 || g[54]!=1 || g[55]!=1 || g[56]!=1 || g[58]!=parent-1 ||
     (parent==3 && (sc->sc_reclaim54_status[7]!=1 || sc->sc_reclaim54_status[6] ||
       sc->sc_reclaim54_status[12]!=3 || sc->sc_reclaim54_status[13]!=sc->sc_cookie_base204 ||
       sc->sc_reclaim54_status[14]!=sc->sc_queue112_produced || sc->sc_vm157_reclaims!=1 ||
       sc->sc_vm157_freed!=4 || sc->sc_vm157_bytes!=4ULL*FTHD85_BYTES)) ||
     sc->sc_run110_state!=4 || sc->sc_run110_error ||
     sc->sc_video119_open || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_video120_busy || sc->sc_pool145_busy || sc->sc_dq153_busy ||
     sc->sc_pool145_count || sc->sc_pool146_exposed || sc->sc_pool146_retired_count!=retired ||
     sc->sc_mmap151_mode || sc->sc_stream152_started || sc->sc_stream152_stopping ||
     sc->sc_queue147_count || sc->sc_queue147_mask || sc->sc_queue147_head ||
     sc->sc_done149_count || sc->sc_done149_mask || sc->sc_done149_head ||
     sc->sc_dq153_completed!=64 || sc->sc_mmap151_published<64 || sc->sc_mmap151_zeroed ||
     sc->sc_mmap151_error || sc->sc_mmap154_error || sc->sc_video120_delivered ||
     sc->sc_stop107_completed!=7 || !sc->sc_irq102_disable_ok ||
     !sc->sc_stop118_requested || !sc->sc_stop118_observed || !sc->sc_stop118_drained ||
     sc->sc_queue112_produced!=sc->sc_mmap151_source ||
     sc->sc_mmap151_published>sc->sc_mmap151_source ||
     !sc->sc_submit116[0] || !sc->sc_submit116[1] ||
     sc->sc_submit116[0]!=sc->sc_done116[0] || sc->sc_submit116[1]!=sc->sc_done116[1] ||
     sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned ||
     sc->sc_submit116[0]+sc->sc_submit116[1]+2!=sc->sc_queue112_produced)return EBUSY;
 for(i=0;i<4;i++)if(sc->sc_pool145[i] || (i<retired ?
     (!sc->sc_retired_serial[i] || (i && sc->sc_retired_serial[i]==sc->sc_retired_serial[0])) :
     sc->sc_retired_serial[i]!=0))return EBUSY;
 produced=sc->sc_queue112_produced;cookie=sc->sc_cookie_base204;
 memset(q,0,64*sizeof(*q));q[11]=parent;q[12]=64;q[13]=produced;q[14]=retired;q[15]=cookie;
 memset(r,0,32*sizeof(*r));r[0]=0x43523534U;r[1]=1;
 memset(&g[51],0,8*sizeof(*g));

 return 0;
}

/* CAM54: cached provenance for ONE retained reopen in recovered generation1.
 * Never dereference parked device/mutex objects as OS objects or access old
 * device DDR. These are host ownership checks only; the inherited reopen
 * admission still checks hardware before BOTH unchanged boundary scans.
 */
/* CAM54: ONE cold session1 -> session2, after the full cold boundary audit.
 * MMAP50..56 hold provenance: admitted,stage,error,parent source,parent DQ.
 * Never reclaim pages, reset hardware or synthesize recovered-generation flags.
 */
static int
fthd_cold54_repeat(struct facetimehd_softc *sc,unsigned int stage)
{
 uint32_t *m=sc->sc_mmap54_status,*f=sc->sc_first54_status;
 unsigned int i;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(stage<1||stage>3)return EINVAL;
 if(sc->sc_recover54_status[3]||sc->sc_recover54_status[9]||sc->sc_park54||
     sc->sc_pm54_status[2]||sc->sc_repeat54_status[2]||sc->sc_session124!=1||
     /* Stage 4 of the cold audit also admits a drained stream closed before DQBUF. */
     f[11]!=1||f[12]||f[13]!=4||f[14]<f[15]||
     f[14]!=sc->sc_queue112_produced||sc->sc_run110_error||
     sc->sc_stop107_completed!=7||!sc->sc_stop118_requested||
     !sc->sc_stop118_observed||!sc->sc_stop118_drained||
     !sc->sc_irq102_disable_ok||sc->sc_irq102_on||sc->sc_irq102_masked||
     sc->sc_pool145_busy||sc->sc_dq153_busy||sc->sc_video120_busy||
     !sc->sc_dma86||!sc->sc_dma86_ready||!sc->sc_live111||
     !fthd_pool145_retired_valid(sc, sc->sc_pool145_triple_reclaimed ? 0 :
     (stage == 1 && sc->sc_pool146_retired_count == 3 ? 3 : 2)))goto out;
 if(stage==1) {
  if(m[50]||sc->sc_run110_state!=4||sc->sc_video119_open||
      sc->sc_worker133||sc->sc_pending131||sc->sc_pool145_count||
      sc->sc_mmap151_mode||sc->sc_stream152_started||sc->sc_stream152_stopping||
      sc->sc_mmap151_error||sc->sc_mmap154_error||sc->sc_mmap151_zeroed||
      sc->sc_queue147_count||sc->sc_queue147_mask||sc->sc_done149_count||sc->sc_done149_mask||
      sc->sc_dq153_completed!=f[15]||sc->sc_mmap151_source!=f[14]||
      m[8]!=1||m[9]||m[10]!=1)goto out;
  for(i=0;i<4;i++)if(sc->sc_pool145[i])goto out;
  memset(m,0,64*sizeof(*m));m[11]=1;m[14]=sc->sc_pool146_retired_count;
  m[50]=1;m[53]=f[14];m[54]=f[15];
 } else if(m[50]!=1||m[51]!=stage-1||m[52]||m[53]!=f[14]||m[54]!=f[15]||
     !sc->sc_video119_open||!fthd_pool145_ordered(sc)||
     (stage==2?(sc->sc_run110_state!=4||sc->sc_worker133||sc->sc_pending131):
      (sc->sc_run110_state!=2||!sc->sc_worker133||sc->sc_pending131!=2)))goto out;
 m[51]=stage;error=0;
out:
 if(m[50])m[52]=(uint32_t)error;

 return error;
}

static int
fthd_recover54_repeat(struct facetimehd_softc *sc,unsigned int stage)
{
 struct facetimehd_softc *old=sc->sc_park54,*boot=sc->sc_boot54;
 uint32_t *q=sc->sc_recover54_status;unsigned int i,j;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(!q[9] && (sc->sc_first54_status[11] || sc->sc_read_prefix)) {
  if(sc->sc_session124>=2)return fthd_cold54_tail(sc,stage);
  return fthd_cold54_repeat(sc,stage);
 }
 if(stage<1 || stage>3)return EINVAL;
 if(q[52] || q[51]!=stage-1 || q[53]!=stage-1)return EALREADY;
 q[51]++;q[53]=stage;q[52]=EBUSY;q[54]=0;
 if(q[0]!=0x43563534U || q[1]!=1 || !q[2] || !q[3] || !q[4] || q[5] ||
     !q[6] || q[7] || q[8] || q[9]!=1 || q[10]!=1 || q[11]!=1 || q[12]!=8 ||
     q[13]!=1 || q[14]<2 || q[15]!=7 || !q[17] || q[31]!=1 || q[32]!=1 ||
     q[34]!=1 || q[35]!=1 || q[36]!=1 || q[37]!=1 || q[38]!=sizeof(*sc) ||
     !old || !boot || old==sc || boot==sc || old==boot ||
     boot->sc_boot54!=boot || boot->sc_dma86 || boot->sc_live111 ||
     old->sc_boot54!=boot || old->sc_park54 ||
     old->sc_session124!=1 || old->sc_run110_state!=4 || old->sc_run110_error ||
     old->sc_video119_open || old->sc_worker133 || old->sc_pending131 ||
     old->sc_stop107_completed!=7 || !old->sc_stop118_drained ||
     !old->sc_irq102_disable_ok || !old->sc_dma86_ready ||
     !old->sc_dma86 || !old->sc_live111 ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_live111 ||
     sc->sc_dma86==old->sc_dma86 || sc->sc_live111==old->sc_live111 ||
     sc->sc_dmat!=old->sc_dmat || sc->sc_pc!=old->sc_pc || sc->sc_tag!=old->sc_tag ||
     sc->sc_video119_child!=old->sc_video119_child || sc->sc_ih134!=old->sc_ih134 ||
     sc->sc_queue112_produced<2 ||
     (sc->sc_session124==1 ? ((!sc->sc_video120_delivered &&
       !(sc->sc_repeat54_status[4] && !sc->sc_repeat54_status[3] &&
         sc->sc_repeat54_status[11]==64 && sc->sc_first54_status[5]==3 && !sc->sc_first54_status[6])) ||
       sc->sc_mmap54_status[11]!=1) :
      ((sc->sc_session124!=2 && sc->sc_session124!=3) || sc->sc_video120_delivered ||
       sc->sc_mmap54_status[11]!=sc->sc_session124 || sc->sc_mmap54_status[12]!=64 ||
       sc->sc_mmap54_status[14]!=(sc->sc_session124==2?2:0))))goto out;
 for(i=0;i<2;i++) {
  if(!old->sc_dma86->buf[i].loaded || !old->sc_dma86->buf[i].map || !old->sc_dma86->buf[i].kva ||
      !sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map || !sc->sc_dma86->buf[i].kva)goto out;
  for(j=0;j<2;j++)if(sc->sc_dma86->buf[i].map==old->sc_dma86->buf[j].map ||
      sc->sc_dma86->buf[i].kva==old->sc_dma86->buf[j].kva)goto out;
 }
 if(sc->sc_repeat54_status[4]) {
  uint32_t *r=sc->sc_repeat54_status;
  if(r[3] || r[52] || sc->sc_dma86!=sc->sc_repeat54_dma || sc->sc_live111!=sc->sc_repeat54_live ||
      sc->sc_vm157_reclaims!=2 || sc->sc_vm157_freed!=4 || sc->sc_vm157_bytes!=4ULL*FTHD85_BYTES)goto out;
  for(i=0;i<2;i++)if(sc->sc_dma86->buf[i].map!=sc->sc_repeat54_maps[i] ||
      sc->sc_dma86->buf[i].kva!=sc->sc_repeat54_kvas[i])goto out;
  r[16]++;r[17]=sc->sc_session124;r[18]=stage;r[19]=1;
 }
 q[55]=1;q[56]=1;q[57]=old->sc_session124;q[58]=sc->sc_session124;
 q[54]=1;error=0;
out:
 q[52]=(uint32_t)error;

 return error;
}

/* CAM54: CPU-only pool admission for a recovered session2 STREAMON.
 * No hardware IO or device allocation. Existing hardware/fence/ring checks
 * remain required after this gate. Native READ repeats retain pool-free rules.
 */
static int
fthd_mmap54_gate(struct facetimehd_softc *sc,unsigned int stage)
{
 uint32_t *q=sc->sc_mmap54_status;unsigned int i,j;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 const unsigned int mm = q[11] - sc->sc_read_epochs;
 const int initial = sc->sc_read_prefix && q[11] == sc->sc_read_prefix &&
     !sc->sc_read_epochs && q[50] == 1;
 if (q[11] <= sc->sc_read_epochs)
  return EBUSY;
 if(q[11]<1 || (q[50]?q[11]>=FTHD131_SESSIONS:q[11]>3) ||
     q[14] != (initial ? 0U : q[50] && q[11] == 1 ?
     (sc->sc_pool145_triple_reclaimed ? 0U :
     (stage == 1 && sc->sc_pool146_retired_count == 3 ? 3U : 2U)) :
     (q[50] ? ((mm&1U)?2U:0U) : (q[11]==2?2U:0U))) ||
     sc->sc_pool146_retired_count!=q[14])return EBUSY;
 for(i=0;i<q[14];i++) {
  if(!sc->sc_retired_serial[i])return EBUSY;
  for(j=0;j<i;j++)if(sc->sc_retired_serial[i]==sc->sc_retired_serial[j])return EBUSY;
  for(j=0;j<4;j++)if(sc->sc_pool145[j] && fthd_capture_header(sc->sc_pool145[j])->serial==sc->sc_retired_serial[i])return EBUSY;
 }
 if(!q[2])return sc->sc_pool145_count || sc->sc_mmap151_mode || sc->sc_stream152_started?EBUSY:0;
 if(stage<2 || stage>3 || q[6] || q[5]!=stage-2)return EBUSY;
 q[5]++;q[7]=stage;q[6]=EBUSY;
 if(!fthd_pool145_ordered(sc) || sc->sc_pool145_busy ||
     sc->sc_done149_count || sc->sc_done149_mask || sc->sc_done149_head ||
     sc->sc_stream152_stopping || sc->sc_dq153_busy || sc->sc_diag149_sequence)goto out;
 if(stage==2) {
  if(q[4] || sc->sc_mmap151_mode || sc->sc_stream152_started ||
      !sc->sc_boundary123_probe || sc->sc_run110_state!=4 || sc->sc_worker133 || sc->sc_pending131)goto out;
 } else if(q[3] || !q[4] || !sc->sc_mmap151_mode || !sc->sc_stream152_started ||
     sc->sc_boundary123_probe || sc->sc_run110_state!=2 || !sc->sc_worker133 || sc->sc_pending131!=sc->sc_session124+1)goto out;
 error=0;
out:
 q[6]=(uint32_t)error;

 return error;
}

static int
fthd_mmap54_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[64];
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;if(newp || newlen)return EPERM;
 memcpy(q,sc->sc_mmap54_status,sizeof(q));q[0]=0x434d3534U;q[1]=1;
 q[16]=sc->sc_run110_state;q[17]=(uint32_t)sc->sc_run110_error;q[18]=sc->sc_worker133;
 q[19]=sc->sc_video119_open;q[20]=sc->sc_session124;q[21]=sc->sc_mmap151_mode;
 q[22]=sc->sc_stream152_started;q[23]=sc->sc_stream152_stopping;q[24]=sc->sc_pool145_count;
 q[25]=sc->sc_pool146_exposed;q[26]=sc->sc_queue147_count;q[27]=sc->sc_queue147_mask;
 q[28]=sc->sc_done149_count;q[29]=sc->sc_done149_mask;q[30]=sc->sc_mmap151_source;
 q[31]=sc->sc_mmap151_published;q[32]=sc->sc_mmap151_skipped;q[33]=sc->sc_mmap151_zeroed;
 q[34]=sc->sc_dq153_completed;q[35]=sc->sc_dq153_eagain;q[36]=sc->sc_dq153_generation;
 q[37]=sc->sc_stop107_completed;q[38]=sc->sc_irq102_disable_ok;q[39]=sc->sc_stop118_drained;
 q[40]=sc->sc_submit116[0];q[41]=sc->sc_submit116[1];q[42]=sc->sc_done116[0];q[43]=sc->sc_done116[1];
 q[44]=sc->sc_queue112_produced;q[45]=sc->sc_video120_delivered;q[46]=sc->sc_pool146_retired_count;
 q[47]=(uint32_t)sc->sc_last162_us;q[48]=(uint32_t)(sc->sc_last162_us>>32);
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}

/* Only a delivered native read with no MMAP or recovery history. */
static int
fthd_read_parent(struct facetimehd_softc *sc)
{
 /* META describes the incoming request. The completed READ is
  * identified by its delivered frame and empty mapping history. */
 return ((sc->sc_meta54_status[12] == 2 || sc->sc_meta54_status[12] == 1) &&
     !sc->sc_read_prefix && sc->sc_video120_delivered && !sc->sc_first54_status[2] &&
     !sc->sc_first54_status[11] && !sc->sc_recover54_status[3] &&
     !sc->sc_recover54_status[9] && !sc->sc_park54 &&
     !sc->sc_pm54_status[2] && !sc->sc_repeat54_status[2] &&
     !sc->sc_auto55_status[2] && sc->sc_auto55_pm == AUTO55_IDLE &&
     !sc->sc_active56_status[2] && !sc->sc_active56_front &&
     !sc->sc_active56_engine && !sc->sc_mmap54_status[2] &&
     !sc->sc_pool145_count && !sc->sc_pool146_retired_count &&
     !sc->sc_pool146_exposed && !sc->sc_queue147_count &&
     !sc->sc_done149_count && !sc->sc_dq153_completed &&
     sc->sc_video120_delivered <= sc->sc_queue112_produced &&
     sc->sc_buf88_returned[0] && sc->sc_buf88_returned[1] &&
     sc->sc_stop118_drained && sc->sc_stop107_completed == 7 &&
     !sc->sc_read_epochs && !sc->sc_read_mmap_parent &&
     !sc->sc_mmap54_status[50] && !sc->sc_mmap54_status[14] &&
     !sc->sc_mmap151_mode && !sc->sc_stream152_started &&
     !sc->sc_stream152_stopping && !sc->sc_queue147_mask &&
     !sc->sc_done149_mask && !sc->sc_mmap151_source &&
     !sc->sc_mmap151_published);
}

/* Advance the read-only chain once, under the kernel lock. The previous
 * three-stage admission must belong to this exact completed session.
 * No MMAP epochs or recovery receipts are created here. */
static int
fthd_read_next(struct facetimehd_softc *sc)
{
 uint32_t *r = sc->sc_reopen54_status;
 unsigned int parent = sc->sc_session124;

 KERNEL_ASSERT_LOCKED();
 if (parent < 2 || parent >= FTHD131_SESSIONS ||
     !fthd_read_parent(sc) || sc->sc_meta54_status[2] != 2 ||
     sc->sc_run110_state != 4 || sc->sc_run110_error ||
     sc->sc_video119_open || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_video120_busy || sc->sc_dq153_busy || sc->sc_pool145_busy ||
     !sc->sc_stop118_requested || !sc->sc_stop118_observed ||
     !sc->sc_irq102_disable_ok || !sc->sc_restart124_attempted ||
     sc->sc_submit116[0] != sc->sc_done116[0] ||
     sc->sc_submit116[1] != sc->sc_done116[1] ||
     (uint64_t)sc->sc_submit116[0] + sc->sc_submit116[1] !=
     sc->sc_requeue108_returned ||
     sc->sc_mmap54_status[11] != parent - 1 ||
     r[2] != 1 || r[3] != 3 || r[4] || r[5] != 1 || r[6] != 3 ||
     r[7] != parent - 1 || r[8] != parent)
  return EBUSY;
 memset(r + 2, 0, sizeof(sc->sc_reopen54_status) - 2 * sizeof(*r));
 sc->sc_mmap54_status[11] = parent;
 return 0;
}

/* Recheck hardware at admission, before the boundary scan and in the worker. */
static int
fthd_reopen54_check(struct facetimehd_softc *sc,unsigned int stage)
{
 uint32_t *q=sc->sc_reopen54_status,pci[64],pm;unsigned int i;int error=EBUSY;
 int read_parent, initial;
 uint32_t *m = sc->sc_mmap54_status;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_REOPEN58
 if(sc->sc_active56_front && sc->sc_active56_front->sc_open58_status[2])return fthd_open58_engine_gate(sc,stage);
#endif

 q[0]=0x43523534U;q[1]=1;
 if(stage<1 || stage>3)return EINVAL;
 if((error=fthd_auto55_context(sc,4))!=0)return error;
 read_parent = fthd_read_parent(sc);
 if(stage==1) {
  if(sc->sc_session124>=2 && sc->sc_session124<FTHD131_SESSIONS) {
   error = read_parent ? fthd_read_next(sc) : fthd_mmap54_next(sc);
   if (error)
    return error;
  } else if(sc->sc_session124!=1)return EOPNOTSUPP;
  if(q[2])return EALREADY;
  if(sc->sc_run110_state!=4 || sc->sc_video119_open || sc->sc_worker133 ||
      sc->sc_pending131)return EBUSY;
  if(sc->sc_session124==1)sc->sc_mmap54_status[11]=1;
  if (read_parent && sc->sc_meta54_status[12] == 1) {
   sc->sc_read_prefix = sc->sc_session124;
   m[50] = 1;
   m[53] = sc->sc_queue112_produced;
   m[54] = sc->sc_video120_delivered;
   m[55] = sc->sc_session124;
   m[56] = 0;
  }
  q[2]=1;q[7]=sc->sc_session124;q[8]=sc->sc_session124+1;
 } else if(!q[2] || q[4] || !q[5] || q[6]!=stage-1)return EBUSY;
 q[3]++;q[6]=stage;q[4]=EIO;q[5]=0;
 initial = sc->sc_read_prefix && sc->sc_read_prefix == sc->sc_session124;
 if (initial) {
  error = EBUSY;
  if (sc->sc_read_epochs || sc->sc_read_mmap_parent ||
      sc->sc_meta54_status[12] != 1 || sc->sc_first54_status[2] ||
      sc->sc_recover54_status[3] || sc->sc_recover54_status[9] ||
      sc->sc_park54 || sc->sc_active56_status[2] || sc->sc_auto55_status[2] ||
      sc->sc_auto55_pm != AUTO55_IDLE || sc->sc_pool146_retired_count ||
      sc->sc_video120_busy || sc->sc_dq153_completed ||
      m[50] != 1 || m[51] != stage - 1 || m[52] ||
      m[11] != sc->sc_session124 || m[55] != m[11] || m[14] || m[56] ||
      m[53] != sc->sc_queue112_produced || !m[54] || m[54] > m[53] ||
      m[54] != sc->sc_video120_delivered ||
      q[7] != m[11] || q[8] != m[11] + 1 ||
      (stage == 1 ? (!read_parent || sc->sc_meta54_status[2] != 2) :
      (sc->sc_meta54_status[2] != 3 || m[2] != 1 || sc->sc_pool145_count != 2)))
   goto out;
 } else if (read_parent) {
  if (sc->sc_session124 != 1 &&
      (sc->sc_mmap54_status[11] != sc->sc_session124 ||
      q[7] != sc->sc_session124 || q[8] != sc->sc_session124 + 1)) {
   error = EBUSY;
   goto out;
  }
 } else if((error=fthd_recover54_repeat(sc,stage))!=0)goto out;
 if((initial || !read_parent || sc->sc_session124 == 1) &&
     (error=fthd_mmap54_gate(sc,stage))!=0)goto out;
 error=EBUSY;
 if(!sc->sc_native54_status[5] || sc->sc_native54_status[4] ||
     !sc->sc_native54_status[31] || !sc->sc_video120_active ||
     !sc->sc_run110_registered || sc->sc_session124<1 || sc->sc_session124>=FTHD131_SESSIONS ||
     !sc->sc_stream122 || sc->sc_run110_error ||
     sc->sc_stop107_completed!=7 || !sc->sc_irq102_disable_ok ||
     sc->sc_irq102_on || sc->sc_irq102_masked ||
     !sc->sc_stop118_requested || !sc->sc_stop118_observed || !sc->sc_stop118_drained ||
     sc->sc_pool145_busy || sc->sc_dq153_busy ||
     !sc->sc_mapped || sc->sc_memsz<0xd130 || !sc->sc_fw_mapped ||
     sc->sc_fwsz<FTHD88_LIMIT || !sc->sc_isp_mapped || sc->sc_ispsz<0x41028 ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_isp_started)goto out;
 if(stage==2 && (!sc->sc_video119_open || sc->sc_run110_state!=4 ||
     sc->sc_worker133 || sc->sc_pending131))goto out;
 if(stage==3 && (!sc->sc_video119_open || sc->sc_run110_state!=2 ||
     !sc->sc_worker133 || sc->sc_pending131!=sc->sc_session124+1))goto out;
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);q[16]=pci[1];q[17]=pm;
 if(pci[0]!=0x157014e4U || (pci[1]&0x406U)!=0x406U ||
     pm==0xffffffffU || (pm&3U)){error=ENXIO;goto out;}
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i]){error=ENXIO;goto out;}
 if(!fthd_irq102_fenced(sc,NULL) || pci_conf_read(sc->sc_pc,sc->sc_tag,0x94)!=0){error=EIO;goto out;}
 q[9]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000);
 q[10]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120);
 q[11]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124);
 if(q[9]!=0x12U || q[10]!=0x1104U || q[11]!=0x5bfU){error=EIO;goto out;}
 q[12]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd108);
 q[13]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd104);
 if(q[12]!=8 || q[13]!=12){error=EIO;goto out;}
 q[14]=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);
 q[15]=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);
 if(q[14]!=1 || q[15]!=0){error=EIO;goto out;}
 q[5]=1;error=0;
out:
 if (initial) { m[51] = stage; m[52] = (uint32_t)error; }
 q[4]=(uint32_t)error;

 return error;
}
static int
fthd_reopen54_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[32];
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 memcpy(q,sc->sc_reopen54_status,sizeof(q));q[0]=0x43523534U;q[1]=1;
 q[18]=sc->sc_run110_state;q[19]=(uint32_t)sc->sc_run110_error;
 q[20]=sc->sc_worker133;q[21]=sc->sc_video119_open;q[22]=sc->sc_session124;
 q[23]=sc->sc_stop107_completed;q[24]=sc->sc_irq102_disable_ok;
 q[25]=sc->sc_stop118_drained;q[26]=sc->sc_cookie_base204;
 q[27]=sc->sc_submit116[0];q[28]=sc->sc_submit116[1];
 q[29]=sc->sc_done116[0];q[30]=sc->sc_done116[1];q[31]=sc->sc_queue112_produced;
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}

/* CAM54: closed first-MMAP idle gate. No device I/O. */
static int
fthd_pm54_idle(struct facetimehd_softc *sc,unsigned int retired)
{
 uint32_t *q=sc->sc_first54_status;unsigned int i,j;int error;
 KERNEL_ASSERT_LOCKED();
 if((error=fthd_recover54_idle(sc))!=0)return error;
 if(q[2]!=1 || q[3] || q[4]!=1 || q[5]!=3 || q[6] || q[7]!=3 ||
     sc->sc_mmap54_status[8]!=1 || sc->sc_mmap54_status[9] || sc->sc_mmap54_status[10]!=1 ||
     sc->sc_dq153_completed!=64 || sc->sc_mmap151_published<64 || sc->sc_mmap151_zeroed ||
     sc->sc_mmap151_error || sc->sc_mmap154_error || sc->sc_video120_delivered ||
     sc->sc_queue112_produced!=sc->sc_mmap151_source ||
     sc->sc_mmap151_published>sc->sc_mmap151_source || sc->sc_queue112_produced<64 ||
     sc->sc_stream152_stopping || sc->sc_pool146_exposed ||
     sc->sc_queue147_count || sc->sc_queue147_mask || sc->sc_done149_count || sc->sc_done149_mask ||
     !sc->sc_submit116[0] || !sc->sc_submit116[1] ||
     sc->sc_submit116[0]!=sc->sc_done116[0] || sc->sc_submit116[1]!=sc->sc_done116[1] ||
     sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned ||
     sc->sc_requeue108_returned+2!=sc->sc_queue112_produced ||
     sc->sc_pool146_retired_count!=retired || retired>2)return EBUSY;
 for(i=0;i<4;i++) {
  if(sc->sc_pool145[i])return EBUSY;
  if(i>=retired){if(sc->sc_retired_serial[i])return EBUSY;continue;}
  if(!sc->sc_retired_serial[i])return EIO;
  for(j=0;j<i;j++)if(sc->sc_retired_serial[i]==sc->sc_retired_serial[j])return EIO;
 }
 return 0;
}

/* Root/BKL control58: explicit one-generation preparation after full MMAP close.
 * VM claim prevents reclaim while any object/admission remains. Existing
 * reclaim157 frees only CPU copies; the existing live boundary audit arms S3.
 */
static int
fthd_pm54_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_pm54_status,vm[8];unsigned int unit;int command,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  uint32_t snap[64];memcpy(snap,q,sizeof(snap));snap[0]=0x43503534U;snap[1]=1;
  snap[29]=sc->sc_recover54_status[11];snap[30]=sc->sc_vm157_reclaims;snap[31]=sc->sc_vm157_freed;
  snap[56]=sc->sc_pool146_retired_count;snap[57]=sc->sc_run110_state;snap[58]=sc->sc_worker133;
  snap[59]=sc->sc_video119_open;snap[60]=sc->sc_session124;
  return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=1)return EINVAL;
 if(q[2])return EALREADY;
 if(sc->sc_recover54_status[3] || sc->sc_recover54_status[4] || sc->sc_recover54_status[6] ||
     sc->sc_vm157_reclaims || sc->sc_vm157_freed || sc->sc_vm157_bytes)return EBUSY;
 if((error=fthd_pm54_idle(sc,2))!=0)return error;
 q[0]=0x43503534U;q[1]=1;q[2]=1;q[3]=EIO;
 q[8]=fthd_cookie124(sc);q[9]=sc->sc_queue112_produced;q[10]=sc->sc_dq153_completed;
 unit=sc->sc_video119_child->dv_unit;udv_video157_status(unit,vm);memcpy(&q[32],vm,sizeof(vm));
 q[11]=vm[7];q[24]=sc->sc_dq153_generation;
 if(vm[0]!=1 || !vm[2] || vm[3] || vm[4] || vm[5] || vm[6] || vm[7]==0xffffffffU || q[24]==0xffffffffU){error=EBUSY;goto out;}
 error=fthd_reclaim157(sc);if(error)goto out;
 q[5]=sc->sc_vm157_freed;q[6]=(uint32_t)sc->sc_vm157_bytes;q[7]=sc->sc_vm157_reclaims;
 q[25]=sc->sc_dq153_generation;q[28]=sc->sc_pool146_retired_count;
 udv_video157_status(unit,vm);memcpy(&q[40],vm,sizeof(vm));q[12]=vm[7];
 if(q[5]!=2 || q[6]!=2U*FTHD85_BYTES || q[7]!=1 || q[28] ||
     vm[0]!=1 || vm[3] || vm[4] || vm[5] || vm[6] || q[12]!=q[11]+1){error=EIO;goto out;}
 if((error=fthd_pm54_idle(sc,0))!=0)goto out;
 error=fthd_recover54_arm(sc);if(error)goto out;
 q[4]=1;
out:
 q[3]=(uint32_t)error;

 return error;
}

/* First-MMAP recovery provenance, checked before queue, before hardware init,
 * and before CH_START. Never dereference old softc as an OS device object.
 */
static int
fthd_pm54_context(struct facetimehd_softc *sc,unsigned int phase)
{
 struct facetimehd_softc *old=sc->sc_park54,*boot=sc->sc_boot54;
 uint32_t *q=sc->sc_pm54_status,*g=sc->sc_recover54_status;unsigned int i,j;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(!g[9])return g[3] || g[6] || sc->sc_park54 || q[2]?EBUSY:0;
 if(phase<1 || phase>3 || q[17] || q[16]!=phase-1 || q[18]!=phase-1)return EALREADY;
 q[16]++;q[18]=phase;q[17]=EBUSY;q[19]=0;
 if(q[2]!=1 || q[3] || q[4]!=1 || q[5]!=2 || q[6]!=2U*FTHD85_BYTES || q[7]!=1 || q[10]!=64 ||
     sc->sc_vm157_reclaims!=1 || sc->sc_vm157_freed!=2 || sc->sc_vm157_bytes!=2ULL*FTHD85_BYTES ||
     g[3]!=1 || g[5] || g[6]!=1 || g[7] || g[8] || g[9]!=1 || g[10]!=1 || g[11]!=1 || g[12]!=8 ||
     g[13]!=1 || g[14]!=q[9] || g[15]!=7 || g[16]!=q[8] || g[31]!=1 || g[32]!=1 ||
     g[34]!=1 || g[35]!=1 || g[36]!=1 || g[37]!=1 || g[38]!=sizeof(*sc) ||
     !old || !boot || old==sc || boot==sc || old==boot || boot->sc_boot54!=boot ||
     boot->sc_dma86 || boot->sc_live111 || old->sc_boot54!=boot || old->sc_park54 ||
     old->sc_session124!=1 || old->sc_run110_state!=4 || old->sc_run110_error ||
     old->sc_video119_open || old->sc_worker133 || old->sc_pending131 ||
     old->sc_stop107_completed!=7 || !old->sc_stop118_drained || !old->sc_irq102_disable_ok ||
     !old->sc_dma86 || !old->sc_dma86_ready || !old->sc_live111 || old->sc_pool146_retired_count ||
     old->sc_pm54_status[4]!=1 || old->sc_pm54_status[8]!=q[8] || old->sc_pm54_status[9]!=q[9] ||
     old->sc_dq153_completed!=64 || old->sc_video120_delivered ||
     sc->sc_dmat!=old->sc_dmat || sc->sc_pc!=old->sc_pc || sc->sc_tag!=old->sc_tag ||
     sc->sc_video119_child!=old->sc_video119_child || sc->sc_ih134!=old->sc_ih134 ||
     (sc->sc_live111 && sc->sc_live111==old->sc_live111))goto out;
 for(i=0;i<4;i++)if(old->sc_pool145[i] || old->sc_retired_serial[i])goto out;
 for(i=0;i<2;i++)if(!old->sc_dma86->buf[i].loaded || !old->sc_dma86->buf[i].map || !old->sc_dma86->buf[i].kva)goto out;
 q[22]=1;
 if(phase<3) {if(sc->sc_dma86 || sc->sc_dma86_ready)goto out;}
 else {
  if(!sc->sc_dma86 || !sc->sc_dma86_ready || sc->sc_dma86==old->sc_dma86 || !sc->sc_live111)goto out;
  for(i=0;i<2;i++) {
   if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map || !sc->sc_dma86->buf[i].kva)goto out;
   for(j=0;j<2;j++)if(sc->sc_dma86->buf[i].map==old->sc_dma86->buf[j].map ||
       sc->sc_dma86->buf[i].kva==old->sc_dma86->buf[j].kva)goto out;
  }
  q[20]=1;
 }
 if(sc->sc_live111)q[21]=1;
 q[19]=1;error=0;
out:
 q[17]=(uint32_t)error;

 return error;
}

/* CAM54: first-MMAP CPU pool admission, no device I/O or resource mutation.
 * Phases: STREAMON before queue; first worker before hardware prepare; preCH.
 */
static int
fthd_first54_gate(struct facetimehd_softc *sc,unsigned int phase)
{
 uint32_t *q=sc->sc_first54_status;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(!q[2] || phase<1 || phase>3 || q[6] || q[5]!=phase-1)return EALREADY;
 q[5]++;q[7]=phase;q[6]=EBUSY;
 if((error=fthd_auto55_context(sc,phase))!=0)goto out;
 if((error=fthd_pm54_context(sc,phase))!=0)goto out;
 error=EBUSY;
 if(!sc->sc_run110_registered || !sc->sc_video119_open || !sc->sc_fw_pending ||
     !fthd_pool145_ordered(sc) || sc->sc_pool145_busy || sc->sc_dq153_busy ||
     sc->sc_pool146_retired_count || sc->sc_retired_serial[0] || sc->sc_retired_serial[1] ||
     sc->sc_retired_serial[2] || sc->sc_retired_serial[3] ||
     sc->sc_done149_count || sc->sc_done149_mask || sc->sc_done149_head ||
     sc->sc_diag149_sequence || sc->sc_mmap151_source || sc->sc_mmap151_published ||
     sc->sc_mmap151_error || sc->sc_mmap154_error || sc->sc_stream152_stopping ||
     sc->sc_start88_published || sc->sc_cancel124)goto out;
 if(phase==1) {
  if(q[4] || sc->sc_run110_state!=1 || sc->sc_session124 || sc->sc_worker133 ||
      sc->sc_pending131 || sc->sc_video120_active || sc->sc_stream122 ||
      sc->sc_stream152_started || sc->sc_mmap151_mode || sc->sc_native54_status[2] ||
      sc->sc_dma86 || sc->sc_isp_started || sc->sc_live111 || sc->sc_queue112_ready)goto out;
 } else {
  if(q[3] || !q[4] || sc->sc_run110_state!=3 || sc->sc_session124!=1 ||
      !sc->sc_worker133 || sc->sc_pending131 || !sc->sc_video120_active || !sc->sc_stream122 ||
      !sc->sc_stream152_started || !sc->sc_mmap151_mode || !sc->sc_live111 || !sc->sc_queue112_ready)goto out;
  if(phase==2) {
   if(sc->sc_dma86 || sc->sc_isp_started || !sc->sc_native54_status[3] ||
       sc->sc_native54_status[5])goto out;
  } else if(!sc->sc_native54_status[5] || sc->sc_native54_status[4] ||
      sc->sc_native54_status[3] || !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_isp_started)goto out;
 }
 error=0;
out:
 q[6]=(uint32_t)error;

 return error;
}
/* CAM54: do not return first STREAMON while cold hardware is still preparing.
 * Chromium156 restarts on its first 1s poll timeout. Wait for an actual DONE
 * publication, with BKL released by tsleep;never manufacture readable data.
 * Only cached ownership fields are read;no CPU/DMA pointer crosses the sleep.
 * FIRST status words57..63: attempted,ready,error,sleeps,seq,elapsed_ms,count.
 */
static int
fthd_first54_wait(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_first54_status;uint64_t start,now;unsigned int slot,index;
 int error=EIO,wait_error;
 KERNEL_ASSERT_LOCKED();
 if(q[57])return EALREADY;
 q[57]=1;q[59]=EIO;start=fthd_clock116();

 for(;;) {
  now=fthd_clock116();
  if(now<start){error=EIO;break;}
  q[62]=(uint32_t)((now-start)/1000000ULL);
  if(now-start>=120000000000ULL){error=ETIMEDOUT;break;}
  if(sc->sc_run110_state==5){error=sc->sc_run110_error?sc->sc_run110_error:EIO;break;}
  if(!sc->sc_video119_open||sc->sc_cancel124||sc->sc_stream152_stopping){error=ECANCELED;break;}
  if(!sc->sc_mmap151_mode||!sc->sc_stream152_started||sc->sc_mmap151_error||
      sc->sc_mmap154_error||(sc->sc_run110_state!=2&&sc->sc_run110_state!=3)){error=EIO;break;}
  if(sc->sc_done149_count) {
   error=EIO;
   if(q[5]!=3||q[6]||!sc->sc_native54_status[5]||sc->sc_native54_status[4]||
       !sc->sc_native54_status[31]||(sc->sc_pool145_count!=2 && sc->sc_pool145_count!=3)||
       sc->sc_done149_count>sc->sc_pool145_count||sc->sc_done149_head>=4||
       !sc->sc_mmap151_published)break;
   slot=sc->sc_done149_head;index=sc->sc_done149[slot];
   if(index>=sc->sc_pool145_count||index>=4||
       !(sc->sc_done149_mask&(1U<<index))||(sc->sc_queue147_mask&(1U<<index))||
       !sc->sc_done149_seq[index]||sc->sc_done149_seq[index]>sc->sc_mmap151_source)break;
   q[58]=1;q[61]=sc->sc_done149_seq[index];q[63]=sc->sc_done149_count;error=0;break;
  }
  if(q[60]==0xffffffffU){error=EOVERFLOW;break;}
  q[60]++;
  wait_error=tsleep_nsec(&sc->sc_dq153_busy,PWAIT,"fthdon",100000000ULL);
  if(wait_error&&wait_error!=EWOULDBLOCK){error=wait_error;break;}
 }
 q[59]=(uint32_t)error;
 if (error && !(error == ENOMEM && sc->sc_first54_snap == FTHD_SNAP_FAILED))
  sc->sc_stop118_requested = 1;

 return error;
}

static int
fthd_second54_wait(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_mmap54_status;uint64_t start,now;unsigned int slot,index;
 int error=EIO,wait_error;
 KERNEL_ASSERT_LOCKED();
 if(q[57])return EALREADY;
 q[57]=1;q[59]=EIO;start=fthd_clock116();

 for(;;) {
  now=fthd_clock116();
  if(now<start){error=EIO;break;}
  q[62]=(uint32_t)((now-start)/1000000ULL);
  if(now-start>=120000000000ULL){error=ETIMEDOUT;break;}
  if(sc->sc_run110_state==5){error=sc->sc_run110_error?sc->sc_run110_error:EIO;break;}
  if(!sc->sc_video119_open||sc->sc_cancel124||sc->sc_stream152_stopping){error=ECANCELED;break;}
  if(!sc->sc_mmap151_mode||!sc->sc_stream152_started||sc->sc_mmap151_error||
      sc->sc_mmap154_error||(sc->sc_run110_state!=2&&sc->sc_run110_state!=3)){error=EIO;break;}
  if(sc->sc_done149_count) {
   error=EIO;
   if(q[5]!=2||q[6]||sc->sc_reopen54_status[6]!=3||sc->sc_reopen54_status[4]||!sc->sc_native54_status[5]||sc->sc_native54_status[4]||
       !sc->sc_native54_status[31]||(sc->sc_pool145_count!=2 && sc->sc_pool145_count!=3)||
       sc->sc_done149_count>sc->sc_pool145_count||sc->sc_done149_head>=4||
       !sc->sc_mmap151_published)break;
   slot=sc->sc_done149_head;index=sc->sc_done149[slot];
   if(index>=sc->sc_pool145_count||index>=4||
       !(sc->sc_done149_mask&(1U<<index))||(sc->sc_queue147_mask&(1U<<index))||
       !sc->sc_done149_seq[index]||sc->sc_done149_seq[index]>sc->sc_mmap151_source)break;
   q[58]=1;q[61]=sc->sc_done149_seq[index];q[63]=sc->sc_done149_count;error=0;break;
  }
  if(q[60]==0xffffffffU){error=EOVERFLOW;break;}
  q[60]++;
  wait_error=tsleep_nsec(&sc->sc_dq153_busy,PWAIT,"fthdon",100000000ULL);
  if(wait_error&&wait_error!=EWOULDBLOCK){error=wait_error;break;}
 }
 q[59]=(uint32_t)error;
 if(error)sc->sc_stop118_requested=1;

 return error;
}

static int
fthd_first54_streamon(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_first54_status,*m=sc->sc_mmap54_status;int error;
 int create_failed = 0, ordinary, saved_eof = sc->sc_mmap154_eof;
 KERNEL_ASSERT_LOCKED();
 if(q[2])return EALREADY;
 q[2]=m[2]=1;q[3]=m[3]=EIO;
 error=fthd_first54_gate(sc,1);
	if (error) {
		/*
		 * Phase 1 of an ordinary first start only checks cached
		 * state. Allow another attempt without changing MMAP or
		 * the queued buffers. Recovery has its own phase counters.
		 */
		if (sc->sc_auto55_status[2] == 0 &&
		    sc->sc_recover54_status[9] == 0 &&
		    q[5] == 1 && q[7] == 1) {
			q[2] = m[2] = 0;
			q[5] = q[6] = q[7] = 0;
		}
		goto out;
	}
 sc->sc_dq153_completed=sc->sc_dq153_eagain=0;
 sc->sc_mmap151_source=sc->sc_mmap151_published=sc->sc_mmap151_skipped=sc->sc_mmap151_zeroed=0;
 sc->sc_mmap154_eof=sc->sc_mmap154_error=0;sc->sc_mmap151_error=0;
 sc->sc_mmap151_mode=sc->sc_stream152_started=1;sc->sc_dq153_generation++;
 sc->sc_trace176[0]=FTHD181_ABI;sc->sc_trace176[1]=sc->sc_trace176[2]=0;
 memset(sc->sc_wait179,0,sizeof(sc->sc_wait179));
 q[3]=m[3]=0;q[4]=m[4]=1; /* worker may run while kthread_create yields */
 ordinary = sc->sc_auto55_status[2] == 0 && sc->sc_recover54_status[9] == 0;
 if (ordinary && !sc->sc_active56_front && !sc->sc_stop118_requested)
  sc->sc_first54_snap = FTHD_SNAP_ARMED;
 error = fthd_queue132_start(sc, 1, 1, ordinary ? &create_failed : NULL);
 if (create_failed) {
  sc->sc_mmap151_mode = sc->sc_stream152_started = 0;
  sc->sc_mmap154_eof = saved_eof;
  q[2] = m[2] = q[4] = m[4] = 0;
  q[5] = q[6] = q[7] = 0;
  fthd_notify121(sc);
 } else if(error){sc->sc_mmap151_mode=sc->sc_stream152_started=0;sc->sc_mmap154_eof=1;sc->sc_mmap154_error=error;}
out:
 if (!error) {
  error = fthd_first54_wait(sc);
  if (sc->sc_first54_snap == FTHD_SNAP_FAILED) {
   if (error == ENOMEM && sc->sc_run110_state == 5 &&
       !sc->sc_worker133 && !sc->sc_pending131 && sc->sc_video119_open &&
       !sc->sc_cancel124 && !sc->sc_stream152_stopping &&
       !sc->sc_stop118_requested && sc->sc_session124 == 1 &&
       sc->sc_mmap151_mode && sc->sc_stream152_started &&
       q[5] == 1 && fthd_pool145_ordered(sc) && !sc->sc_done149_count) {
    sc->sc_run110_error = 0;
    sc->sc_run110_state = 1;
    sc->sc_session124 = sc->sc_video120_active = sc->sc_stream122 = 0;
    sc->sc_mmap151_mode = sc->sc_stream152_started = 0;
    sc->sc_mmap154_eof = saved_eof;
    q[2] = m[2] = q[4] = m[4] = 0;
    q[5] = q[6] = q[7] = 0;
    memset(&q[57], 0, 7 * sizeof(*q));
   } else
    sc->sc_stop118_requested = 1;
   fthd_notify121(sc);
  }
 }
 sc->sc_first54_snap = FTHD_SNAP_IDLE;
 q[3]=m[3]=(uint32_t)error;q[4]=m[4]=!error;

 return error;
}
static int
fthd_first54_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[64];
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;if(newp || newlen)return EPERM;
 memcpy(q,sc->sc_first54_status,sizeof(q));q[0]=0x43463534U;q[1]=1;
 q[8]=sc->sc_mmap54_status[8];q[9]=sc->sc_mmap54_status[9];q[10]=sc->sc_mmap54_status[10];
 q[16]=sc->sc_run110_state;q[17]=(uint32_t)sc->sc_run110_error;q[18]=sc->sc_worker133;
 q[19]=sc->sc_video119_open;q[20]=sc->sc_session124;q[21]=sc->sc_mmap151_mode;
 q[22]=sc->sc_stream152_started;q[23]=sc->sc_stream152_stopping;q[24]=sc->sc_pool145_count;
 q[25]=sc->sc_pool146_exposed;q[26]=sc->sc_queue147_count;q[27]=sc->sc_queue147_mask;
 q[28]=sc->sc_done149_count;q[29]=sc->sc_done149_mask;q[30]=sc->sc_mmap151_source;
 q[31]=sc->sc_mmap151_published;q[32]=sc->sc_mmap151_skipped;q[33]=sc->sc_mmap151_zeroed;
 q[34]=sc->sc_dq153_completed;q[35]=sc->sc_dq153_eagain;q[36]=sc->sc_dq153_generation;
 q[37]=sc->sc_stop107_completed;q[38]=sc->sc_irq102_disable_ok;q[39]=sc->sc_stop118_drained;
 q[40]=sc->sc_submit116[0];q[41]=sc->sc_submit116[1];q[42]=sc->sc_done116[0];q[43]=sc->sc_done116[1];
 q[44]=sc->sc_queue112_produced;q[45]=sc->sc_video120_delivered;q[46]=sc->sc_pool146_retired_count;
 q[47]=(uint32_t)sc->sc_last162_us;q[48]=(uint32_t)(sc->sc_last162_us>>32);
 q[49]=sc->sc_native54_status[7];q[50]=sc->sc_native54_status[5];q[51]=sc->sc_native54_status[31];
 q[52]=sc->sc_native54_status[4];q[53]=sc->sc_fw_pending;q[54]=sc->sc_dma86_ready;q[55]=sc->sc_isp_started;
 q[56]=sc->sc_recover54_status[11];
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}

/* First native READ or admitted first MMAP, in the existing process-context worker. No reuse
 * of diagnostic admission flags to pretend an idle device or completed phase.
 * All allocations preceding this point are host-only snapshots; no DMA exists.
 */
#define NATIVE54_STEP(n,expr) do { \
 uint64_t fthd67_step; \
 q[6]=(n); \
 fthd67_step=fthd_lat64_begin(sc,102,(n),0); \
 error=(expr); \
 fthd_lat64_end(fthd67_step,error); \
 if (!error) { \
  error=fthd_cold72_pause(sc,1,(n)); \
 } \
 if(error)goto out; \
} while(0)
static int
fthd_native54_prepare_lat67_impl(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_native54_status,pci[64],pm,v;unsigned int i;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(q[2])return EALREADY;
 q[0]=0x434e3534U;q[1]=1;q[2]=q[3]=1;q[4]=EIO;q[6]=1;

 if(sc->sc_dev.dv_cfdata->cf_flags!=103 || !sc->sc_run110_registered ||
     !sc->sc_cam4_saved || sc->sc_run110_state!=3 || !sc->sc_worker133 ||
     sc->sc_pending131 || sc->sc_session124!=1 || !sc->sc_fw_pending ||
     !sc->sc_video119_open || !sc->sc_video120_active || sc->sc_cancel124 ||
     !sc->sc_queue112_ready || !sc->sc_live111 || sc->sc_dma86 || sc->sc_isp_started ||
     sc->sc_irq102_on ||
     sc->sc_probe135_armed || sc->sc_irq136_active || sc->sc_cam30_attempted ||
     sc->sc_cam20_selected || sc->sc_cam5_link_attempted || sc->sc_cam6_ddr_attempted ||
     sc->sc_cam7_mem_attempted || sc->sc_cam8_fw_attempted || sc->sc_cam9_attempted ||
     sc->sc_cam10_prep_attempted || sc->sc_cam17_clear_attempted ||
     sc->sc_cam17_attempted || sc->sc_cam34_status[2] || sc->sc_cam54_status[2])goto out;
 if(sc->sc_first54_status[2]) {
  if((error=fthd_first54_gate(sc,2))!=0)goto out;
 } else if(sc->sc_stream152_started || sc->sc_mmap151_mode)goto out;
 if(!sc->sc_mapped || sc->sc_memsz<0xd130 || !sc->sc_fw_mapped ||
     sc->sc_fwsz<0x2000000U || !sc->sc_isp_mapped || sc->sc_ispsz<0xc3020U){error=ENXIO;goto out;}
 for(i=0;i<64;i++)pci[i]=pci_conf_read(sc->sc_pc,sc->sc_tag,i*4);
 pm=fthd_cam4_pmcsr(pci);q[12]=pci[1];q[13]=pm;
 if(pci[0]!=0x157014e4U || (pci[1]&0x406U)!=0x406U ||
     pm==0xffffffffU || (pm&3U)){error=ENXIO;goto out;}
 for(i=0;i<6;i++)if(pci[4+i]!=sc->sc_cam4_bootbars[i]){error=ENXIO;goto out;}
 if(!fthd_irq102_fenced(sc,NULL)){error=EIO;goto out;}
 q[8]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000);
 q[9]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120);
 q[10]=bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124);
 if(q[8]==0x12U && q[9]==0x1104U && q[10]==0x5bfU)q[7]=1;
 else if(q[8]==2U && q[10]==0x157014e4U)q[7]=2;
 else {error=EIO;goto out;}
 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x40004);if(v){error=EBUSY;goto out;}
 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41004);if(v){error=EBUSY;goto out;}
 v=bus_space_read_4(sc->sc_ispt,sc->sc_isph,0x41000);if(v==0xffffffffU || (v&0xf0U)){error=EBUSY;goto out;}
 NATIVE54_STEP(2,fthd_cam17_clear87(sc));sc->sc_s2_clear87_done=1;
 NATIVE54_STEP(3,fthd_s2_link(sc));
 if(bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd000)!=0x12U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd120)!=0x1104U ||
     bus_space_read_4(sc->sc_memt,sc->sc_memh,0xd124)!=0x5bfU){error=EIO;goto out;}
 NATIVE54_STEP(4,fthd_ddr_preinit(sc));
 NATIVE54_STEP(5,fthd_ctrl9c_prepare(sc));
 NATIVE54_STEP(6,fthd_s2_pll_observe(sc,1));
 NATIVE54_STEP(7,fthd_ddr_pll_initial(sc));
 NATIVE54_STEP(8,fthd_ddr_straps(sc));
 NATIVE54_STEP(9,fthd_vdl_calibrate(sc));
 NATIVE54_STEP(10,fthd_vdl_override(sc));
 NATIVE54_STEP(11,fthd_vtt_setup(sc));
 NATIVE54_STEP(12,fthd_phy_prepare(sc));
 NATIVE54_STEP(13,fthd_ddr_first_command(sc));
 NATIVE54_STEP(14,fthd_ddr_config(sc));
 NATIVE54_STEP(15,fthd_ddr_modes(sc));
 NATIVE54_STEP(16,fthd_ddr_final(sc));
 NATIVE54_STEP(17,fthd_ddr31_test(sc));
 sc->sc_cam54_status[25]=2;
 NATIVE54_STEP(18,fthd_s2_prepare54(sc));
 q[5]=1;error=0;
out:
 q[4]=(uint32_t)error;q[3]=0;

 return error;
}

static int
fthd_native54_prepare(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,101,0,0);
 int error=fthd_native54_prepare_lat67_impl(sc);
 fthd_lat64_end(seq,error);return error;
}
#undef NATIVE54_STEP

static int
fthd_native54_late(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_native54_status;int error=EIO;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_ACTIVE56
 if(fthd_active56_gate(sc))return EBUSY;
#endif

 if(!q[5] || q[4] || q[3] || q[29] || !sc->sc_worker133 ||
     sc->sc_run110_state!=3 || sc->sc_session124!=1 || sc->sc_start88_published)return EBUSY;
 q[29]=1;q[30]=EIO;
 if(sc->sc_first54_status[2] && (error=fthd_first54_gate(sc,3))!=0)goto out;
 error=EIO;
 if(sc->sc_cancel124 || !sc->sc_video119_open){error=ECANCELED;goto out;}
 if(!sc->sc_cam54_status[22] || sc->sc_cam54_status[21] ||
     sc->sc_cam54_status[25]!=2 || !sc->sc_isp_started ||
     pci_conf_read(sc->sc_pc,sc->sc_tag,0)!=0x157014e4U ||
     !fthd_irq102_fenced(sc,NULL))goto out;
 error=0;
out:
 q[30]=(uint32_t)error;q[31]=!error;

 return error;
}

static int
fthd_native54_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t snap[32];
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 memcpy(snap,sc->sc_native54_status,sizeof(snap));snap[0]=0x434e3534U;snap[1]=1;
 snap[14]=sc->sc_run110_registered;snap[15]=sc->sc_cam54_status[6];
 snap[16]=sc->sc_run110_state;snap[17]=(uint32_t)sc->sc_run110_error;
 snap[18]=sc->sc_worker133;snap[19]=sc->sc_video119_open;snap[20]=sc->sc_video120_active;
 snap[21]=sc->sc_session124;snap[22]=sc->sc_queue112_produced;snap[23]=sc->sc_video120_delivered;
 snap[24]=sc->sc_stop107_completed;snap[25]=sc->sc_irq102_disable_ok;
 snap[26]=sc->sc_start88_published;snap[27]=sc->sc_start88_completed;
 return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
}

/* CAM54: automatic pre-firmware preparation, called by CAM8 once after
 * S2/DDR/memory-test guards. Original D108=8, then D104=12, including the
 * original posting/barrier helper. Node51 only returns cached evidence.
 * Failure blocks firmware loading; no rollback or retry.
 */
static int
fthd_s2_prepare54(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_cam54_status;int error;
 KERNEL_ASSERT_LOCKED();
 if(q[2] || !sc->sc_mapped || sc->sc_memsz<0xd10c)return EBUSY;
 q[0]=0x43413534U;q[1]=1;q[12]=8;q[13]=12;q[24]=1;
 q[23]=q[25]==2?sc->sc_native54_status[7]:sc->sc_cam20_mode;
 q[2]=q[4]=1;q[3]=1;q[5]=EIO;
 q[15]=1;error=fthd_cam54_read(sc,8,0xd108);if(error)goto out;
 q[15]=2;error=fthd_cam54_read(sc,9,0xd104);if(error)goto out;
 {
  q[15]=3;q[7]++;

  fthd_s2_write(sc,0xd108,8);
  q[15]=4;q[7]++;

  fthd_s2_write(sc,0xd104,12);
 }
 q[15]=5;error=fthd_cam54_read(sc,10,0xd108);if(error)goto out;
 q[15]=6;error=fthd_cam54_read(sc,11,0xd104);if(error)goto out;
 if(q[10]!=8 || q[11]!=12){error=EIO;goto out;}
 error=0;q[6]=1;
out:
 q[5]=(uint32_t)error;q[4]=0;

 return error;
}
static int
fthd_cam54_prepare(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_cam54_status;int error;pcireg_t fence;
 KERNEL_ASSERT_LOCKED();
 q[0]=0x43413534U;q[1]=1;q[12]=8;q[13]=12;q[23]=q[25]==2?sc->sc_native54_status[7]:sc->sc_cam20_mode;q[24]=1;
 if(q[2] || !sc->sc_cam34_status[3] || sc->sc_cam8_fw_attempted ||
     sc->sc_cam8_fw_active || sc->sc_cam9_attempted || sc->sc_cam9_active ||
     sc->sc_cam10_prep_attempted || sc->sc_cam10_start_attempted ||
     !sc->sc_mapped || sc->sc_memsz<0xd10c)return EBUSY;
 if((error=fthd_cam8_fw_guard(sc))!=0)return error;
 if(!fthd_irq102_fenced(sc,&fence))return EIO;
 q[25]=1;
 return fthd_s2_prepare54(sc);
}

static int
fthd_cam54_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_cam54_status,snap[32];
 KERNEL_ASSERT_LOCKED();
 if(newp || newlen)return EPERM;
 if(!oldlenp)return EINVAL;
 q[0]=0x43413534U;q[1]=1;q[12]=8;q[13]=12;q[23]=q[25]==2?sc->sc_native54_status[7]:sc->sc_cam20_mode;q[24]=1;
 memcpy(snap,q,sizeof(snap));
 return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
}

/* CAM54: explicit CPU-only lifetime experiment; called under BKL/root MIB.
 * Action1 checks that the lease refuses a claim while mappings survive close.
 * It NEVER frees. Action2 uses the existing reclaim157 only after no VM object
 * or admission remains, with exact STOP/closed/parent and count provenance.
 */
static int
fthd_reclaim54_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_reclaim54_status,*m=sc->sc_mmap54_status,vm[8];
 unsigned int i,unit;int action,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  uint32_t snapshot[64];memcpy(snapshot,q,sizeof(snapshot));snapshot[0]=0x434c3534U;snapshot[1]=1;
  snapshot[28]=sc->sc_pool146_retired_count;snapshot[29]=sc->sc_vm157_reclaims;
  snapshot[30]=sc->sc_vm157_freed;snapshot[31]=sc->sc_dq153_generation;
  return sysctl_rdstruct(oldp,oldlenp,NULL,snapshot,sizeof(snapshot));
 }
 if(!newp || newlen!=sizeof(action) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&action,sizeof(action)))!=0)return error;
 if(action!=1 && action!=2)return EINVAL;
 if((action==1 && q[2]) || (action==2 && q[5]))return EALREADY;
 if(!sc->sc_video119_child || sc->sc_session124!=3 || sc->sc_run110_state!=4 ||
     sc->sc_run110_error || sc->sc_video119_open || sc->sc_worker133 || sc->sc_pending131 ||
     sc->sc_pool145_count || sc->sc_pool145_busy || sc->sc_video120_busy || sc->sc_dq153_busy ||
     sc->sc_pool146_exposed || sc->sc_pool146_retired_count!=4 ||
     sc->sc_mmap151_mode || sc->sc_stream152_started || sc->sc_stream152_stopping ||
     sc->sc_queue147_count || sc->sc_queue147_mask || sc->sc_done149_count || sc->sc_done149_mask ||
     sc->sc_stop107_completed!=7 || !sc->sc_irq102_disable_ok || sc->sc_irq102_on || sc->sc_irq102_masked ||
     !sc->sc_stop118_requested || !sc->sc_stop118_observed || !sc->sc_stop118_drained ||
     sc->sc_dq153_completed!=64 || sc->sc_mmap151_published<64 || sc->sc_mmap151_zeroed ||
     sc->sc_mmap151_error || sc->sc_mmap154_error ||
     sc->sc_mmap151_source!=sc->sc_queue112_produced || sc->sc_mmap151_published>sc->sc_mmap151_source ||
     !sc->sc_submit116[0] || !sc->sc_submit116[1] ||
     sc->sc_submit116[0]!=sc->sc_done116[0] || sc->sc_submit116[1]!=sc->sc_done116[1] ||
     sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned ||
     sc->sc_requeue108_returned+2!=sc->sc_queue112_produced ||
     m[2]!=1 || m[3] || m[4]!=1 || m[5]!=2 || m[6] || m[7]!=3 || m[8]!=1 || m[9] || m[10]!=1 ||
     m[11]!=2 || m[14]!=2 || sc->sc_reopen54_status[3]!=3 || sc->sc_reopen54_status[4] ||
     sc->sc_recover54_status[11]!=1 || sc->sc_recover54_status[51]!=3 || sc->sc_recover54_status[52] ||
     sc->sc_vm157_reclaims || sc->sc_vm157_freed || sc->sc_vm157_bytes)return EBUSY;
 for(i=0;i<4;i++)if(sc->sc_pool145[i] || !sc->sc_retired_serial[i])return EBUSY;
 unit=sc->sc_video119_child->dv_unit;udv_video157_status(unit,vm);
 q[0]=0x434c3534U;q[1]=1;
 if(action==1) {
  q[2]=1;q[3]=EIO;memcpy(&q[32],vm,sizeof(vm));
  if(vm[0]!=1 || !vm[2] || vm[3] || !vm[4] || vm[5] || vm[6])return EBUSY;
  error=udv_video157_reclaim_begin(unit);q[3]=(uint32_t)error;
  if(!error){udv_video157_reclaim_end(unit);q[3]=EIO;return EIO;}
  if(error==EBUSY)q[4]=1;

  return error;
 }
 if(!q[2] || q[3]!=EBUSY || q[4]!=1)return EBUSY;
 q[5]=1;q[6]=EIO;memcpy(&q[40],vm,sizeof(vm));
 if(vm[0]!=1 || !vm[2] || vm[3] || vm[4] || vm[5] || vm[6]){q[6]=EBUSY;return EBUSY;}
 q[8]=4;q[12]=3;q[13]=sc->sc_cookie_base204;q[14]=sc->sc_queue112_produced;q[15]=sc->sc_dq153_completed;
 q[24]=sc->sc_dq153_generation;
 error=fthd_reclaim157(sc);q[6]=(uint32_t)error;
 q[9]=sc->sc_pool146_retired_count;q[10]=sc->sc_vm157_freed;
 q[11]=(uint32_t)sc->sc_vm157_bytes;q[25]=sc->sc_dq153_generation;
 udv_video157_status(unit,&q[48]);
 if(!error && (q[9] || q[10]!=4 || q[11]!=4U*FTHD85_BYTES || sc->sc_vm157_reclaims!=1 ||
     q[48]!=1 || q[51] || q[52] || q[53] || q[54] || q[55]!=q[47]+1))error=EIO;
 q[6]=(uint32_t)error;q[7]=!error;

 return error;
}

/* Bounded continuation of the tested recovered first-MMAP session. CPU-only
 * reclamation uses the original VM claim. No current or parked DMA is freed. */
static int
fthd_repeat54_idle(struct facetimehd_softc *sc,unsigned int retired)
{
 unsigned int i,j;uint32_t *g=sc->sc_recover54_status,*p=sc->sc_pm54_status;
 KERNEL_ASSERT_LOCKED();
 if(g[9]!=1 || g[10]!=1 || g[11]!=1 || g[8] || !sc->sc_park54 ||
     p[2]!=1 || p[3] || p[4]!=1 || p[16]!=3 || p[17] || p[18]!=3 ||
     p[19]!=1 || p[20]!=1 || p[21]!=1 || p[22]!=1 ||
     !sc->sc_run110_registered || !sc->sc_video119_child || sc->sc_run110_state!=4 || sc->sc_run110_error ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video119_open || sc->sc_video120_busy ||
     !sc->sc_video120_active || !sc->sc_stream122 || sc->sc_video120_delivered ||
     !sc->sc_native54_status[5] || sc->sc_native54_status[4] || !sc->sc_native54_status[31] ||
     sc->sc_stop107_completed!=7 || !sc->sc_stop118_requested || !sc->sc_stop118_observed ||
     !sc->sc_stop118_drained || !sc->sc_irq102_disable_ok || sc->sc_irq102_on || sc->sc_irq102_masked ||
     sc->sc_irq136_active || sc->sc_probe135_armed || !sc->sc_dma86 || !sc->sc_dma86_ready ||
     !sc->sc_live111 || !sc->sc_queue112_ready || sc->sc_pool145_count || sc->sc_pool145_busy ||
     sc->sc_dq153_busy || sc->sc_mmap151_mode || sc->sc_stream152_started || sc->sc_stream152_stopping ||
     sc->sc_pool146_exposed || sc->sc_queue147_count || sc->sc_queue147_mask ||
     sc->sc_done149_count || sc->sc_done149_mask || sc->sc_dq153_completed!=64 ||
     sc->sc_mmap151_published<64 || sc->sc_mmap151_zeroed || sc->sc_mmap151_error || sc->sc_mmap154_error ||
     sc->sc_queue112_produced!=sc->sc_mmap151_source || sc->sc_mmap151_published>sc->sc_mmap151_source ||
     !sc->sc_submit116[0] || !sc->sc_submit116[1] ||
     sc->sc_submit116[0]!=sc->sc_done116[0] || sc->sc_submit116[1]!=sc->sc_done116[1] ||
     sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned ||
     sc->sc_requeue108_returned+2!=sc->sc_queue112_produced ||
     sc->sc_pool146_retired_count!=retired || retired>4 || sc->sc_dq153_generation==0xffffffffU)return EBUSY;
 for(i=0;i<4;i++) {
  if(sc->sc_pool145[i])return EBUSY;
  if(i>=retired){if(sc->sc_retired_serial[i])return EBUSY;continue;}
  if(!sc->sc_retired_serial[i])return EIO;
  for(j=0;j<i;j++)if(sc->sc_retired_serial[i]==sc->sc_retired_serial[j])return EIO;
 }
 return 0;
}
static int
fthd_repeat54_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=sc->sc_repeat54_status,*m=sc->sc_mmap54_status,*g=sc->sc_recover54_status,vm[8];
 unsigned int unit,i,action;int command,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp && !newlen) {
  uint32_t snap[64];memcpy(snap,q,sizeof(snap));snap[0]=0x43583534U;snap[1]=1;
  snap[24]=sc->sc_run110_state;snap[25]=(uint32_t)sc->sc_run110_error;snap[26]=sc->sc_worker133;
  snap[27]=sc->sc_video119_open;snap[28]=sc->sc_session124;snap[29]=sc->sc_pool146_retired_count;
  snap[30]=sc->sc_vm157_reclaims;snap[31]=sc->sc_vm157_freed;
  snap[48]=(uint32_t)sc->sc_vm157_bytes;snap[49]=(uint32_t)(sc->sc_vm157_bytes>>32);
  snap[50]=sc->sc_repeat54_dma!=NULL;snap[51]=sc->sc_repeat54_live!=NULL;
  return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp || newlen!=sizeof(command) || oldp || *oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=1 && command!=2)return EINVAL;
 action=(unsigned int)command;
 if(action==1) {
  if(q[2])return EALREADY;
  if(sc->sc_session124!=1 || sc->sc_first54_status[2]!=1 || sc->sc_first54_status[3] ||
      sc->sc_first54_status[4]!=1 || sc->sc_first54_status[5]!=3 || sc->sc_first54_status[6] ||
      m[2]!=1 || m[3] || m[4]!=1 || m[5] || m[6] || m[7] || m[8]!=1 || m[9] || m[10]!=1 ||
      sc->sc_reopen54_status[2] || g[51] || sc->sc_vm157_reclaims!=1 || sc->sc_vm157_freed!=2 ||
      sc->sc_vm157_bytes!=2ULL*FTHD85_BYTES)return EBUSY;
 } else {
  if(q[52])return EALREADY;
  if(!q[4] || q[3] || q[16]!=6 || q[17]!=2 || q[18]!=3 || q[19]!=1 ||
      sc->sc_session124!=3 || m[11]!=2 || m[14]!=2 || m[5]!=2 || m[6] || m[7]!=3 ||
      m[2]!=1 || m[3] || m[4]!=1 || m[8]!=1 || m[9] || m[10]!=1 ||
      g[51]!=3 || g[52] || g[53]!=3 || g[58]!=2 ||
      sc->sc_vm157_reclaims!=2 || sc->sc_vm157_freed!=4 || sc->sc_vm157_bytes!=4ULL*FTHD85_BYTES ||
      sc->sc_dma86!=sc->sc_repeat54_dma || sc->sc_live111!=sc->sc_repeat54_live)return EBUSY;
 }
 if((error=fthd_repeat54_idle(sc,action==1?2:4))!=0)return error;
 unit=sc->sc_video119_child->dv_unit;udv_video157_status(unit,vm);
 if(action==1) {q[0]=0x43583534U;q[1]=1;q[2]=1;q[3]=EIO;memcpy(&q[32],vm,sizeof(vm));
  q[7]=vm[7];q[9]=fthd_cookie124(sc);q[10]=sc->sc_queue112_produced;q[11]=sc->sc_dq153_completed;q[12]=sc->sc_dq153_generation;}
 else {q[52]=1;q[53]=EIO;q[57]=vm[7];q[59]=sc->sc_dq153_generation;}
 if(vm[0]!=1 || !vm[2] || vm[3] || vm[4] || vm[5] || vm[6] || vm[7]==0xffffffffU){error=EBUSY;goto out;}
 error=fthd_reclaim157(sc);if(error)goto out;
 udv_video157_status(unit,vm);
 if(vm[0]!=1 || vm[3] || vm[4] || vm[5] || vm[6] ||
     vm[7]!=(action==1?q[7]:q[57])+1 || sc->sc_pool146_retired_count ||
     sc->sc_vm157_reclaims!=(action==1?2U:3U) || sc->sc_vm157_freed!=(action==1?4U:8U) ||
     sc->sc_vm157_bytes!=(action==1?4ULL:8ULL)*FTHD85_BYTES){error=EIO;goto out;}
 if(action==1) {
  memcpy(&q[40],vm,sizeof(vm));q[5]=2;q[6]=2U*FTHD85_BYTES;q[8]=vm[7];q[13]=sc->sc_dq153_generation;
  q[14]=sc->sc_vm157_reclaims;q[15]=sc->sc_vm157_freed;
  sc->sc_repeat54_dma=sc->sc_dma86;sc->sc_repeat54_live=sc->sc_live111;
  for(i=0;i<2;i++){sc->sc_repeat54_maps[i]=sc->sc_dma86->buf[i].map;sc->sc_repeat54_kvas[i]=sc->sc_dma86->buf[i].kva;}
  memset(m,0,64*sizeof(*m));m[11]=1;m[12]=64;m[13]=q[10];m[15]=q[9];
  memset(sc->sc_reopen54_status,0,sizeof(sc->sc_reopen54_status));memset(&g[51],0,8*sizeof(*g));q[4]=1;
 } else {q[55]=4;q[56]=4U*FTHD85_BYTES;q[58]=vm[7];q[60]=sc->sc_dq153_generation;q[54]=1;}
 error=0;
out:
 q[action==1?3:53]=(uint32_t)error;

 return error;
}

/* CAM54: internal CPU-only reclaim before the next cold capture pair.
 * Node61 uses repeat[32..63], disjoint from the recovered-only repeat mode.
 * No DMA allocation/map or device register is freed, reset or written.
 */
static int
fthd_cpu54_reclaim(struct facetimehd_softc *sc)
{
 uint32_t *q=&sc->sc_repeat54_status[32],*m=sc->sc_mmap54_status,vm[8];
 void *dma=sc->sc_dma86,*live=sc->sc_live111;
 unsigned int unit,parent=sc->sc_session124,prior;int error;
 const unsigned int mm = parent - sc->sc_read_epochs;
 const int triple = mm == 2 && sc->sc_pool145_triple_reclaimed;
 const unsigned int batch = triple ? 3 : 4;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_read_mmap_parent || parent<=sc->sc_read_epochs || mm<2 || parent>=FTHD131_SESSIONS || (mm&1U))return EOPNOTSUPP;
 prior=triple ? 1 : mm/2-1;
 if(q[2] && (q[3] || !q[4] || q[13]!=mm-2))return EALREADY;
 if(sc->sc_recover54_status[3]||sc->sc_recover54_status[9]||sc->sc_park54||
     sc->sc_pm54_status[2]||sc->sc_repeat54_status[2]||
     !sc->sc_video119_child||sc->sc_run110_state!=4||sc->sc_run110_error||
     sc->sc_video119_open||sc->sc_worker133||sc->sc_pending131||sc->sc_video120_busy||
     sc->sc_pool145_busy||sc->sc_dq153_busy||sc->sc_pool145_count||sc->sc_pool146_exposed||
     sc->sc_pool146_retired_count!=batch||sc->sc_mmap151_mode||sc->sc_stream152_started||
     sc->sc_stream152_stopping||sc->sc_queue147_count||sc->sc_queue147_mask||
     sc->sc_done149_count||sc->sc_done149_mask||sc->sc_mmap151_error||sc->sc_mmap154_error||
     sc->sc_mmap151_zeroed||!sc->sc_dq153_completed||
     sc->sc_dq153_completed>sc->sc_mmap151_published||
     sc->sc_mmap151_published>sc->sc_mmap151_source||sc->sc_mmap151_source!=sc->sc_queue112_produced||
     sc->sc_stop107_completed!=7||!sc->sc_irq102_disable_ok||sc->sc_irq102_on||sc->sc_irq102_masked||
     !sc->sc_stop118_requested||!sc->sc_stop118_observed||!sc->sc_stop118_drained||
     #ifdef FTHD_SHORT63
     !sc->sc_run110_initial || sc->sc_buf88_published[0]!=1 || sc->sc_buf88_published[1]!=1 ||
     sc->sc_buf88_returned[0]!=1 || sc->sc_buf88_returned[1]!=1 ||
     (uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_stop118_cutoff ||
#else
     !sc->sc_submit116[0]||!sc->sc_submit116[1]||
#endif
     sc->sc_submit116[0]!=sc->sc_done116[0]||sc->sc_submit116[1]!=sc->sc_done116[1]||
     (uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1]!=sc->sc_requeue108_returned||
     (uint64_t)sc->sc_requeue108_returned+2!=sc->sc_queue112_produced||
     m[50]!=1||m[51]!=3||m[52]||m[57]!=1||m[58]!=1||m[59]||
     m[11]!=parent-1||m[14]!=(triple ? 0 : 2)||
     (mm>2 && (m[55]!=parent-1||m[56]!=2))||
     m[8]!=1||m[9]||m[10]!=1||
     sc->sc_vm157_reclaims!=prior||sc->sc_vm157_freed!=batch*prior||
     sc->sc_vm157_bytes!=(uint64_t)batch*prior*FTHD85_BYTES||
     sc->sc_dq153_generation==0xffffffffU||!dma||!live)return EBUSY;
 unit=sc->sc_video119_child->dv_unit;udv_video157_status(unit,vm);
 if(vm[0]!=1||!vm[2]||vm[3]||vm[4]||vm[5]||vm[6]||vm[7]==0xffffffffU)return EBUSY;
 memset(q,0,32*sizeof(*q));q[0]=0x43433534U;q[1]=1;q[2]=1;q[3]=EIO;q[5]=batch;q[13]=mm;q[9]=vm[7];q[11]=sc->sc_dq153_generation;
 memcpy(&q[16],vm,sizeof(vm));
 error=fthd_reclaim157(sc);
 udv_video157_status(unit,vm);memcpy(&q[24],vm,sizeof(vm));
 q[6]=sc->sc_pool146_retired_count;q[7]=sc->sc_vm157_freed-batch*prior;q[8]=(uint32_t)(sc->sc_vm157_bytes-(uint64_t)batch*prior*FTHD85_BYTES);
 q[10]=vm[7];q[12]=sc->sc_dq153_generation;
 if(!error&&(q[6]||q[7]!=batch||sc->sc_vm157_bytes!=(uint64_t)batch*(prior+1)*FTHD85_BYTES||
     sc->sc_vm157_reclaims!=prior+1||q[10]!=q[9]+1||q[12]!=q[11]+1||
     vm[0]!=1||vm[3]||vm[4]||vm[5]||vm[6]||sc->sc_dma86!=dma||sc->sc_live111!=live))error=EIO;
 q[3]=(uint32_t)error;q[4]=!error;

 return error;
}

static int
fthd_cpu54_control(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t *q=&sc->sc_repeat54_status[32];int command,error;
 KERNEL_ASSERT_LOCKED();if(!oldlenp)return EINVAL;
 if(!newp&&!newlen) {
  uint32_t snap[32];memcpy(snap,q,sizeof(snap));snap[0]=0x43433534U;snap[1]=1;
  return sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(snap));
 }
 if(!newp||newlen!=sizeof(command)||oldp||*oldlenp)return EINVAL;
 if((error=copyin(newp,&command,sizeof(command)))!=0)return error;
 if(command!=1)return EINVAL;
 if(q[2])return EALREADY;
 return fthd_cpu54_reclaim(sc);
}

static int
fthd_cpu54_auto(struct facetimehd_softc *sc)
{
 uint32_t *q=&sc->sc_repeat54_status[32];unsigned int parent=sc->sc_session124;
 KERNEL_ASSERT_LOCKED();
 if(parent<2 || parent>=FTHD131_SESSIONS)return EOPNOTSUPP;
 if (parent <= sc->sc_read_epochs || sc->sc_read_mmap_parent)
  return EBUSY;
 parent -= sc->sc_read_epochs; /* q[13] counts MMAP epochs only. */
 if(parent&1U)return 0;
 if(q[2] && q[4] && !q[3] && q[13]==parent)return 0;
 return fthd_cpu54_reclaim(sc);
}

/* Automatic closed-MMAP S3 checkpoint. One parked hardware generation per boot.
 * QUIESCE does not free CPU/DMA or reset the live context: an aborted suspend
 * must leave the old capture path usable. Restoration is deferred to admission.
 */
static int
fthd_auto55_idle(struct facetimehd_softc *sc)
{
 unsigned int i,j,n=sc->sc_pool146_retired_count;
 KERNEL_ASSERT_LOCKED();
 if(!sc->sc_boot54 || !sc->sc_run110_registered || sc->sc_run110_state!=4 ||
     sc->sc_run110_error || !sc->sc_session124 || sc->sc_video119_open ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video120_busy || sc->sc_pool145_busy ||
     sc->sc_dq153_busy || sc->sc_pool145_count || sc->sc_pool146_exposed ||
     sc->sc_mmap151_mode || sc->sc_stream152_started || sc->sc_stream152_stopping ||
     sc->sc_queue147_count || sc->sc_queue147_mask || sc->sc_queue147_head ||
     sc->sc_done149_count || sc->sc_done149_mask || sc->sc_done149_head ||
     sc->sc_mmap151_error || sc->sc_mmap154_error || sc->sc_mmap151_zeroed ||
     !sc->sc_video120_active || !sc->sc_stream122 || sc->sc_video120_delivered ||
     !sc->sc_native54_status[5] || sc->sc_native54_status[4] || !sc->sc_native54_status[31] ||
     !sc->sc_dq153_completed || sc->sc_dq153_completed>sc->sc_mmap151_published ||
     sc->sc_mmap151_published>sc->sc_mmap151_source ||
     sc->sc_mmap151_source!=sc->sc_queue112_produced ||
     sc->sc_stop107_completed!=7 || !sc->sc_stop118_requested ||
     !sc->sc_stop118_observed || !sc->sc_stop118_drained || !sc->sc_irq102_disable_ok ||
     sc->sc_irq102_on || sc->sc_irq102_masked || sc->sc_irq136_active || sc->sc_probe135_armed ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_live111 ||
     sc->sc_submit116[0]!=sc->sc_done116[0] || sc->sc_submit116[1]!=sc->sc_done116[1] ||
     (uint64_t)sc->sc_submit116[0]+sc->sc_submit116[1]+2!=sc->sc_queue112_produced ||
     (n!=2 && n!=4) || sc->sc_recover54_status[3] || sc->sc_recover54_status[9] ||
     sc->sc_park54 || sc->sc_pm54_status[2] || sc->sc_repeat54_status[2])return EBUSY;
 /* A first capture may stop after returning the initial pair, before
  * either slot has been resubmitted. Account for these returns directly. */
 if (!sc->sc_submit116[0] || !sc->sc_submit116[1]) {
  if (sc->sc_session124 != 1 || sc->sc_submit116[0] || sc->sc_submit116[1] ||
      !sc->sc_run110_initial || !sc->sc_buf88_published[0] ||
      !sc->sc_buf88_published[1] || !sc->sc_buf88_returned[0] ||
      !sc->sc_buf88_returned[1] || sc->sc_stop118_cutoff ||
      sc->sc_requeue108_returned)
   return EBUSY;
 }
 for(i=0;i<4;i++) {
  if(sc->sc_pool145[i])return EBUSY;
  if(i>=n){if(sc->sc_retired_serial[i])return EIO;continue;}
  if(!sc->sc_retired_serial[i])return EIO;
  for(j=0;j<i;j++)if(sc->sc_retired_serial[j]==sc->sc_retired_serial[i])return EIO;
 }
 return 0;
}

static void
fthd_auto55_cancel(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *reserved=sc->sc_auto55_old;uint32_t *q=sc->sc_auto55_status;
 KERNEL_ASSERT_LOCKED();
 /* Only the unfilled software reservation may be freed. No owned allocation
  * within a filled shadow is ever released by cancellation. */
 KASSERT(!q[44]);
 sc->sc_auto55_old=NULL;
 if(reserved)free(reserved,M_DEVBUF,sizeof(*reserved));
 q[2]=0;q[22]++;
}

/*
 * After the first closed-camera restore, keep the original shadow as the
 * reference for auto55_context. Recycle the current DMA pair and private
 * snapshots on subsequent resets. The public MMAP pages follow VM157.
 */
static int
fthd_auto55_recycle_check(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *old = sc->sc_auto55_old;
 struct fthd_live111 *p;
 unsigned int i, j;
 int error;

 if (!old || !sc->sc_boot54 || old == sc || old == sc->sc_boot54 ||
     sc->sc_active56_engine || sc->sc_active56_front || sc->sc_active56_irq ||
     sc->sc_auto55_spare_dma || sc->sc_auto55_spare_live ||
     sc->sc_repeat54_dma || sc->sc_repeat54_live || sc->sc_cam34_copy[0] ||
     sc->sc_cam34_copy[1] || sc->sc_auto55_cycles == UINT32_MAX)
  return EBUSY;
 if ((error = fthd_auto55_idle(sc)) != 0 ||
     (error = fthd_auto55_validate(sc, 4, 0)) != 0)
  return error;
 for (i = 0; i < 8; i++) {
  p = sc->sc_queue112[i];
  if (!p || p == sc->sc_live111 || p == old->sc_live111 ||
      sc->sc_auto55_spare_queue[i])
   return EBUSY;
  for (j = 0; j < 8; j++)
   if (p == old->sc_queue112[j] || sc->sc_live111 == old->sc_queue112[j] ||
       (i != j && p == sc->sc_queue112[j]))
    return EBUSY;
 }
 for (i = 0; i < sc->sc_pool146_retired_count; i++)
  for (j = 0; j < old->sc_pool146_retired_count; j++)
   if (sc->sc_retired_serial[i] == old->sc_retired_serial[j])
    return EBUSY;
 return 0;
}

static int
fthd_auto55_repeat_pm(struct facetimehd_softc *sc, int act)
{
 uint32_t *q = sc->sc_auto55_status;
 int error;

 switch (act) {
 case DVACT_QUIESCE:
  if (sleep_mode != SLEEP_SUSPEND || sc->sc_auto55_pm != AUTO55_IDLE ||
      sc->sc_meta54_status[2] || sc->sc_video119_open)
   return EBUSY;
  if ((error = fthd_auto55_recycle_check(sc)) != 0)
   goto veto;
  sc->sc_auto55_pm = AUTO55_QUIESCED;
  error = fthd_recover54_hw(sc, sc->sc_auto55_reset_pending);
  if (!error && !sc->sc_auto55_reset_pending)
   error = sc->sc_session124 == 1 ? fthd_boundary123(sc) : fthd_audit129(sc);
  if (!error)
   error = config_activate_children(&sc->sc_dev, act);
  if (error) {
   sc->sc_auto55_pm = AUTO55_IDLE;
   goto veto;
  }

  return 0;
 case DVACT_SUSPEND:
  if (sc->sc_auto55_pm != AUTO55_QUIESCED)
   return EBUSY;
  error = config_activate_children(&sc->sc_dev, act);
  if (!error)
   sc->sc_auto55_pm = AUTO55_SUSPENDED;
  return error;
 case DVACT_RESUME:
  if (sc->sc_auto55_pm == AUTO55_SUSPENDED)
   sc->sc_auto55_pm = AUTO55_RESUMED;
  return config_activate_children(&sc->sc_dev, act);
 case DVACT_WAKEUP:
  error = config_activate_children(&sc->sc_dev, act);
  if (!error && sc->sc_auto55_pm == AUTO55_RESUMED) {
   error = fthd_recover54_hw(sc, 1);
   if (!error) {
    sc->sc_auto55_reset_pending = 1;
   } else if (!sc->sc_auto55_reset_pending && !fthd_recover54_hw(sc, 0))
    error = sc->sc_session124 == 1 ? fthd_boundary123(sc) : fthd_audit129(sc);
  } else if (!error && sc->sc_auto55_pm == AUTO55_SUSPENDED)
   error = EIO;
  sc->sc_auto55_pm = AUTO55_IDLE;
  if (error) {
   q[2] = 5;
   q[3] = error;
  }
  return 0;
 default:
  return config_activate_children(&sc->sc_dev, act);
 }
veto:
 q[8] = error;

 return error;
}

static int
facetimehd_activate55(struct device *self,int act)
{
 struct facetimehd_softc *sc=(struct facetimehd_softc *)self,*reserved;
 uint32_t *q=sc->sc_auto55_status,vm[8];unsigned int unit;int error;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_ACTIVE56
 if(sc->sc_active56_status[2] || (act==DVACT_QUIESCE && sc->sc_video119_open))
  return fthd_active56_activate(self,act);
#endif

 if (q[2] == 4)
  return fthd_auto55_repeat_pm(sc, act);
 switch(act) {
 case DVACT_QUIESCE:
  if(sleep_mode!=SLEEP_SUSPEND){error=EOPNOTSUPP;goto veto;}
  if(q[2]!=0){error=EBUSY;goto veto;}
  if(!sc->sc_run110_registered || sc->sc_video119_open || sc->sc_meta54_status[2] ||
      sc->sc_worker133 || sc->sc_pending131 || sc->sc_video120_busy ||
      sc->sc_pool145_busy || sc->sc_dq153_busy || sc->sc_pool145_count ||
      sc->sc_stream152_started || sc->sc_stream152_stopping || sc->sc_mmap151_mode ||
      sc->sc_run110_state==2 || sc->sc_run110_state==3){error=EBUSY;goto veto;}
  if((error=config_activate_children(self,act))!=0)goto veto;
  if(!sc->sc_session124) {
   if(sc->sc_run110_state!=1 || !sc->sc_fw_pending || sc->sc_dma86 || sc->sc_live111 ||
       sc->sc_native54_status[2] || sc->sc_pool146_retired_count){error=EBUSY;goto veto;}
   memset(q,0,64*sizeof(*q));q[0]=0x41503535U;q[1]=1;q[2]=1;
   return 0;
  }
  if((error=fthd_auto55_idle(sc))!=0)goto veto;
  if((error=fthd_recover54_hw(sc,0))!=0)goto veto;
  error=sc->sc_session124==1?fthd_boundary123(sc):fthd_audit129(sc);
  if(error)goto veto;
  if(sc->sc_auto55_old){error=EBUSY;goto veto;}
  reserved=malloc(sizeof(*reserved),M_DEVBUF,M_NOWAIT);
  if(!reserved){error=ENOMEM;goto veto;}
  unit=sc->sc_video119_child->dv_unit;udv_video157_status(unit,vm);
  if(vm[0]!=1 || !vm[2] || vm[3] || vm[4] || vm[5] || vm[6] || vm[7]==0xffffffffU) {
   free(reserved,M_DEVBUF,sizeof(*reserved));error=EBUSY;goto veto;
  }
  error=udv_video157_reclaim_begin(unit);
  if(error){free(reserved,M_DEVBUF,sizeof(*reserved));goto veto;}
  memset(q,0,64*sizeof(*q));q[0]=0x41503535U;q[1]=1;q[2]=1;q[4]=1;
  sc->sc_auto55_old=reserved;
  memcpy(&q[24],vm,sizeof(vm));q[14]=vm[7];
  q[9]=sc->sc_session124;q[10]=sc->sc_queue112_produced;q[11]=sc->sc_dq153_completed;
  q[12]=sc->sc_pool146_retired_count;q[13]=sc->sc_dq153_generation;q[16]=sizeof(*reserved);
  q[40]=sc->sc_vm157_freed;q[41]=(uint32_t)sc->sc_vm157_bytes;q[42]=(uint32_t)(sc->sc_vm157_bytes>>32);
  q[46]=sc->sc_meta54_status[5];q[47]=sc->sc_meta54_status[6];q[48]=sc->sc_meta54_status[8];
  udv_video157_reclaim_end(unit);
  udv_video157_status(unit,vm);memcpy(&q[32],vm,sizeof(vm));q[15]=vm[7];
  if(vm[0]!=1 || !vm[2] || vm[3] || vm[4] || vm[5] || vm[6] || q[15]!=q[14]+1) {
   error=EIO;fthd_auto55_cancel(sc);goto veto;
  }

  return 0;
 case DVACT_SUSPEND:
  if(q[2]!=1)return EBUSY;
  if(sc->sc_video119_open || sc->sc_worker133 || sc->sc_pending131)return EBUSY;
  error=config_activate_children(self,act);if(error)return error;
  q[5]=1;q[2]=2;return 0;
 case DVACT_RESUME:
  if(q[2]==2)q[6]=1;
  return config_activate_children(self,act);
 case DVACT_WAKEUP:
  error=config_activate_children(self,act);if(error)return error;
  if(q[2]==1){fthd_auto55_cancel(sc);return 0;} /* abort before SUSPEND */
  if(q[2]!=2)return 0;
  if(!q[4]){q[2]=0;return 0;} /* never-captured camera needs no parked state */
  if(!q[6]){q[2]=5;q[3]=EIO;return EIO;}
  if(fthd_recover54_hw(sc,1)==0) {
   q[2]=3;
   return 0;
  }
  /* A suspend may have been unwound before the firmware transition. Only
   * accept the complete old live signature plus original ring audit. */
  if(fthd_recover54_hw(sc,0)==0 &&
      (sc->sc_session124==1?fthd_boundary123(sc):fthd_audit129(sc))==0) {
   fthd_auto55_cancel(sc);return 0;
  }
  q[2]=5;q[3]=EIO;return EIO;
 default:
  return config_activate_children(self,act);
 }
veto:
 q[8]=(uint32_t)error;

 return error;
}

static int
fthd_auto55_open(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *boot=sc->sc_boot54,*old=sc->sc_auto55_old;
 uint32_t saved[64],*q=sc->sc_auto55_status;int error;
 const size_t begin=__builtin_offsetof(struct facetimehd_softc,sc_dmat);
 const size_t lock=__builtin_offsetof(struct facetimehd_softc,sc_probe135_mtx);
 const size_t after=lock+sizeof(sc->sc_probe135_mtx);
 KERNEL_ASSERT_LOCKED();
 if (q[2] == 4 && sc->sc_auto55_reset_pending) {
  struct fthd_live111 *live = sc->sc_live111, *queue[8];
  struct fthd_dma85_probe *dma = sc->sc_dma86;
  unsigned int cycles = sc->sc_auto55_cycles;

  if (sc->sc_auto55_pm != AUTO55_IDLE || !boot || boot == sc ||
      boot->sc_boot54 != boot || boot->sc_dma86 || boot->sc_live111 ||
      sc->sc_dmat != boot->sc_dmat || sc->sc_ih134 != boot->sc_ih134 ||
      sc->sc_video119_child != boot->sc_video119_child)
   return EBUSY;
  if ((error = fthd_auto55_recycle_check(sc)) != 0 ||
      (error = fthd_recover54_hw(sc, 1)) != 0)
   return error;
  memcpy(queue, sc->sc_queue112, sizeof(queue));
  /* VM157 checks all outstanding user objects/admissions under its lease. */
  if ((error = fthd_reclaim157(sc)) != 0)
   return error;
  memcpy(saved, q, sizeof(saved));
  saved[17] = saved[18] = saved[19] = saved[20] = saved[45] = 0;
  mtx_enter(&sc->sc_probe135_mtx);
  if (sc->sc_irq136_active || sc->sc_probe135_armed) {
   mtx_leave(&sc->sc_probe135_mtx);
   error = EBUSY;
   goto fail;
  }
  memcpy((char *)sc+begin,(char *)boot+begin,lock-begin);
  memcpy((char *)sc+after,(char *)boot+after,sizeof(*sc)-after);
  sc->sc_boot54 = boot;
  sc->sc_auto55_old = old;
  memcpy(q, saved, sizeof(saved));
  sc->sc_auto55_cycles = cycles + 1;
  sc->sc_auto55_spare_dma = dma;
  sc->sc_auto55_spare_live = live;
  memcpy(sc->sc_auto55_spare_queue, queue, sizeof(queue));
  mtx_leave(&sc->sc_probe135_mtx);
  fthd_retire129();

  return 0;
 }
 if(q[2]==0 || q[2]==4)return 0;
 if(q[2]!=3)return q[3]?(int)q[3]:EBUSY;
 if(q[16]!=sizeof(*sc) || !q[4] || !q[5] || !q[6] || q[7] || q[44] || !old || !boot || old==sc || old==boot ||
     boot->sc_boot54!=boot || boot->sc_auto55_old || boot->sc_auto55_status[2] ||
     boot->sc_dma86 || boot->sc_live111 || boot->sc_session124 ||
     sc->sc_session124!=q[9] || sc->sc_queue112_produced!=q[10] || sc->sc_dq153_completed!=q[11] ||
     sc->sc_pool146_retired_count!=q[12] || sc->sc_dq153_generation!=q[13] ||
     sc->sc_video119_child!=boot->sc_video119_child || sc->sc_pc!=boot->sc_pc || sc->sc_tag!=boot->sc_tag ||
     sc->sc_dmat!=boot->sc_dmat || sc->sc_memt!=boot->sc_memt || sc->sc_memh!=boot->sc_memh ||
     sc->sc_memsz!=boot->sc_memsz || sc->sc_fwt!=boot->sc_fwt || sc->sc_fwh!=boot->sc_fwh ||
     sc->sc_fwsz!=boot->sc_fwsz || sc->sc_ispt!=boot->sc_ispt || sc->sc_isph!=boot->sc_isph ||
     sc->sc_ispsz!=boot->sc_ispsz || sc->sc_ih134!=boot->sc_ih134){error=EBUSY;goto fail;}
 if((error=fthd_auto55_idle(sc))!=0)goto fail;
 if((error=fthd_recover54_hw(sc,1))!=0)goto fail;
 mtx_enter(&sc->sc_probe135_mtx);
 if(sc->sc_irq136_active || sc->sc_probe135_armed){mtx_leave(&sc->sc_probe135_mtx);error=EBUSY;goto fail;}
 memcpy(old,sc,sizeof(*old));
 memcpy(saved,q,sizeof(saved));saved[2]=4;saved[7]=1;saved[44]=1;
 memcpy((char *)sc+begin,(char *)boot+begin,lock-begin);
 memcpy((char *)sc+after,(char *)boot+after,sizeof(*sc)-after);
 sc->sc_boot54=boot;sc->sc_auto55_old=old;memcpy(sc->sc_auto55_status,saved,sizeof(saved));
 mtx_leave(&sc->sc_probe135_mtx);
 fthd_retire129();

 return 0;
fail:
 q[2]=5;q[3]=(uint32_t)error;

 return error;
}

static int
fthd_auto55_validate(struct facetimehd_softc *sc,unsigned int phase,int record)
{
 struct facetimehd_softc *old=sc->sc_auto55_old;uint32_t *q=sc->sc_auto55_status;
 unsigned int i,j;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();
 if(q[2]==0)return 0;
 if(q[16]!=sizeof(*sc) || q[2]!=4 || q[3] || q[18] || q[7]!=1 || q[44]!=1 || !old || old==sc ||
     old->sc_auto55_old!=old || old->sc_boot54!=sc->sc_boot54 ||
     old->sc_session124!=q[9] || old->sc_queue112_produced!=q[10] || old->sc_dq153_completed!=q[11] ||
     old->sc_pool146_retired_count!=q[12] || old->sc_run110_state!=4 || old->sc_run110_error ||
     old->sc_video119_open || old->sc_worker133 || old->sc_pending131 ||
     old->sc_stop107_completed!=7 || !old->sc_stop118_drained || !old->sc_irq102_disable_ok ||
     !old->sc_dma86 || !old->sc_dma86_ready || !old->sc_live111 ||
     sc->sc_pc!=old->sc_pc || sc->sc_tag!=old->sc_tag || sc->sc_dmat!=old->sc_dmat ||
     sc->sc_video119_child!=old->sc_video119_child || sc->sc_ih134!=old->sc_ih134 ||
     sc->sc_dma86==old->sc_dma86 || sc->sc_live111==old->sc_live111)goto fail;
 if(phase<1 || phase>4 || (phase<4?q[17]!=phase-1:q[17]!=3))goto fail;
 if(phase<3) {if(sc->sc_dma86 || sc->sc_dma86_ready)goto fail;}
 else {
  if(!sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_live111)goto fail;
  for(i=0;i<2;i++) {
   if(!sc->sc_dma86->buf[i].loaded || !sc->sc_dma86->buf[i].map || !sc->sc_dma86->buf[i].kva ||
       !old->sc_dma86->buf[i].loaded || !old->sc_dma86->buf[i].map || !old->sc_dma86->buf[i].kva)goto fail;
   for(j=0;j<2;j++)if(sc->sc_dma86->buf[i].map==old->sc_dma86->buf[j].map ||
       sc->sc_dma86->buf[i].kva==old->sc_dma86->buf[j].kva)goto fail;
  }
  if(record)q[19]=1;
 }
 if(record){q[20]=1;if(phase<4){q[17]=phase;q[45]=phase;}}
 return 0;
fail:
 if(record)q[18]=(uint32_t)error;
 return error;
}

static int
fthd_auto55_context(struct facetimehd_softc *sc,unsigned int phase)
{
 return fthd_auto55_validate(sc,phase,1);
}

static int
fthd_auto55_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[64];
 KERNEL_ASSERT_LOCKED();if(newp || newlen)return EPERM;
 memcpy(q,sc->sc_auto55_status,sizeof(q));q[0]=0x41503535U;q[1]=1;
 q[50]=sc->sc_session124;q[51]=sc->sc_run110_state;q[52]=(uint32_t)sc->sc_run110_error;
 q[53]=sc->sc_video119_open;q[54]=sc->sc_worker133;q[55]=sc->sc_pending131;
 q[56]=sc->sc_pool146_retired_count;q[57]=sc->sc_auto55_old!=NULL;
 q[58]=sc->sc_auto55_cycles;q[59]=sc->sc_auto55_pm;
 q[60]=sc->sc_auto55_reset_pending;
 q[61]=q[2]==4 && !sc->sc_meta54_status[2] && !q[59] ?
     (uint32_t)fthd_auto55_recycle_check(sc) : EBUSY;
 /* Cached idle check only; no ring access or power transition. */
 q[63]=0xa0550000U | (q[2]==0 && q[50]==1 && q[51]==4 ?
     (uint32_t)fthd_auto55_idle(sc) : EBUSY);
 q[62]=0x52353531U; /* R551: repeat diagnostics available */
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}

/* START61: admit the observed cold Chrome root epoch2 with its two immutable
 * preview CPU buffers. No CPU/DMA free, hardware write or relaxed STOP proof.
 * Snapshot remains sealed through S3 until the first real recovered STOP.
 */
#ifdef FTHD_START61
#if !defined(FTHD_ACTIVE56) || !defined(FTHD_ACTIVE57) || !defined(FTHD_REOPEN58) || !defined(FTHD_IO59)
#error START61 requires the verified ACTIVE/REOPEN/IO59 lifecycle
#endif
static int
fthd_start61_source(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_start61_status,*m=sc->sc_mmap54_status;
 unsigned int i,j,epoch=sc->sc_session124,n=sc->sc_pool146_retired_count;
 const unsigned int count = sc->sc_pool145_count;
 const unsigned int mm = epoch - sc->sc_read_epochs;
 const int replaced_triple = count == 3 && (epoch == 2 || epoch == 3);
 uintptr_t a,b;int error=EBUSY;uint32_t attempts=r[2];
 KERNEL_ASSERT_LOCKED();
 if(attempts==0xffffffffU)return EOVERFLOW;
 memset(r,0,sizeof(sc->sc_start61_status));r[0]=0x53543631U;r[1]=1;r[2]=attempts+1;
 r[4]=epoch;r[5]=n;r[6]=sc->sc_dq153_generation;r[24]=1;
 r[25]=sc->sc_first54_status[58];r[26]=m[58];r[27]=sc->sc_native54_status[31];
 /* Each replacement on the three-buffer path reclaimed one whole triple. */
 if (replaced_triple && (!sc->sc_pool145_triple_reclaimed ||
     sc->sc_vm157_reclaims != epoch - 1 || sc->sc_vm157_freed != 3U * (epoch - 1) ||
     sc->sc_vm157_bytes != 3ULL * (epoch - 1) * FTHD85_BYTES))
  goto out;
 if(sc->sc_active56_status[2] || sc->sc_active56_front || sc->sc_active56_engine ||
     sc->sc_active56_irq || !sc->sc_video119_open || sc->sc_meta54_status[2]!=3 ||
     (count != 2 && !(count == 3 && epoch == 1) && !replaced_triple) ||
     sc->sc_pool146_exposed != (1U << count) - 1 ||
     !sc->sc_pool145[0] || !sc->sc_pool145[1] || sc->sc_pool145[0]==sc->sc_pool145[1] ||
#ifdef FTHD_START62
     (epoch<=sc->sc_read_epochs || epoch>FTHD131_SESSIONS) || n!=((replaced_triple || (mm&1U)) ? 0U : 2U))goto out;
#else
     (epoch!=1 && epoch!=2) || n!=((replaced_triple || epoch==1) ? 0U : 2U))goto out;
#endif
 /* If the first stream closed before dequeue, use its audited DONE receipt. */
 if (sc->sc_read_prefix) {
  /* A read-first boot has no FIRST54 DONE. Require the actual retained
   * restart, its first published frame and the current two-buffer pool.
   * No four-buffer reclaim exists before MMAP pool number three. */
  const uint32_t *re = sc->sc_reopen54_status;
  const uint32_t *c = &sc->sc_repeat54_status[32];

  if (sc->sc_read_prefix > sc->sc_read_epochs || sc->sc_read_mmap_parent ||
      sc->sc_first54_status[2] || sc->sc_first54_status[11] ||
      sc->sc_first54_status[58] || sc->sc_meta54_status[12] != 1 ||
      count != 2 || sc->sc_pool145_triple_reclaimed ||
      sc->sc_recover54_status[9] || sc->sc_repeat54_status[2] ||
      !sc->sc_restart124_attempted || re[7] != epoch - 1 || re[8] != epoch ||
      !sc->sc_mmap151_mode || !sc->sc_stream152_started ||
      sc->sc_stream152_stopping || sc->sc_mmap151_error || sc->sc_mmap154_error ||
      !sc->sc_dq153_completed || sc->sc_dq153_completed > sc->sc_mmap151_published ||
      sc->sc_mmap151_published > sc->sc_mmap151_source ||
      !m[61] || m[61] > sc->sc_mmap151_source || !m[63] || m[63] > count ||
      (mm < 3 && (c[2] || c[13] || sc->sc_vm157_reclaims ||
      sc->sc_vm157_freed || sc->sc_vm157_bytes)))
   goto out;
 } else if (epoch >= 2 && !sc->sc_first54_status[15]) {
  const uint32_t *first = sc->sc_first54_status;
  if (first[11] != 1 || first[12] || first[13] != 4 ||
      !first[58] || first[59] || !first[61] || first[61] > first[14] ||
      !first[63])
   goto out;
 }
 if(!sc->sc_read_prefix && epoch==2 && (sc->sc_first54_status[11]!=1 || sc->sc_first54_status[12] ||
     sc->sc_first54_status[13]!=4 || sc->sc_first54_status[59] ||
     sc->sc_reopen54_status[2]!=1 || sc->sc_reopen54_status[4] || sc->sc_reopen54_status[6]!=3 ||
     m[2]!=1 || m[3] || !m[4] || m[5]!=2 || m[6] || m[7]!=3 ||
     m[11]!=1 || m[14]!=n || m[50]!=1 || m[51]!=3 || m[52] ||
     m[57]!=1 || m[58]!=1 || m[59]))goto out;
#ifdef FTHD_START62
 /* Check cumulative frees and the latest individual VM reclaim separately. */
 if(epoch>=3 || sc->sc_read_prefix) {
  uint32_t *c=&sc->sc_repeat54_status[32];
  unsigned int rounds=(mm-1U)/2U,parent=(mm-1U)&~1U;
  const unsigned int batch = replaced_triple ? 3 : 4;
  if(sc->sc_recover54_status[9] || sc->sc_repeat54_status[2] ||
      (!sc->sc_read_prefix && (sc->sc_first54_status[11]!=1 || sc->sc_first54_status[12] ||
      sc->sc_first54_status[13]!=4 || sc->sc_first54_status[59])) ||
      sc->sc_reopen54_status[2]!=1 || sc->sc_reopen54_status[3]!=3 ||
      sc->sc_reopen54_status[4] || sc->sc_reopen54_status[5]!=1 || sc->sc_reopen54_status[6]!=3 ||
      m[2]!=1 || m[3] || m[4]!=1 || m[5]!=2 || m[6] || m[7]!=3 ||
      m[11]!=epoch-1 || m[14]!=n || m[50]!=1 || m[51]!=3 || m[52] ||
      !m[53] || !m[54] || m[54]>m[53] || m[55]!=epoch-1 || m[56]!=n ||
      m[57]!=1 || m[58]!=1 || m[59] ||
      (!replaced_triple && (sc->sc_vm157_reclaims!=rounds || sc->sc_vm157_freed!=4U*rounds ||
      sc->sc_vm157_bytes!=4ULL*rounds*FTHD85_BYTES)) ||
      ((!sc->sc_read_prefix || rounds) && (c[0]!=0x43433534U || c[1]!=1 || c[2]!=1 || c[3] || c[4]!=1 ||
      c[5]!=batch || c[6] || c[7]!=batch || c[8]!=batch*FTHD85_BYTES || c[13]!=parent ||
      c[9]==0xffffffffU || c[10]!=c[9]+1 ||
      c[11]==0xffffffffU || c[12]!=c[11]+1 ||
      c[16]!=1 || c[18]!=1 || c[19] || c[20] || c[21] || c[22] || c[23]!=c[9] ||
      c[24]!=1 || c[26]!=1 || c[27] || c[28] || c[29] || c[30] || c[31]!=c[10])))goto out;
 }
#endif
 /* Only the current pool has CPU addresses. Check live ranges for
  * overlap and the restart history for duplicate allocation identities. */
 for(i=0;i<count;i++) {
  void *p=sc->sc_pool145[i];
  if(!p)goto out;
  a=(uintptr_t)p;
  if(a+(uintptr_t)FTHD85_BYTES<a)goto out;
  for(j=0;j<i;j++) {
   b=(uintptr_t)sc->sc_pool145[j];
   if(a<b+(uintptr_t)FTHD85_BYTES && b<a+(uintptr_t)FTHD85_BYTES)goto out;
  }
  for(j=0;j<n;j++)
   if(fthd_capture_header(p)->serial==sc->sc_retired_serial[j])goto out;
 }
 for(i=0;i<n;i++) {
  if(!sc->sc_retired_serial[i])goto out;
  for(j=0;j<i;j++)
   if(sc->sc_retired_serial[j]==sc->sc_retired_serial[i])goto out;
 }
 for(i=n;i<4;i++)if(sc->sc_retired_serial[i])goto out;
 for(i=0;i<4;i++)sc->sc_start61_serial[i]=sc->sc_retired_serial[i];
 r[7]=r[12]=r[22]=r[28]=1;error=0;
#ifdef FTHD_START62
 r[30]=sc->sc_vm157_reclaims;r[31]=sc->sc_vm157_freed;
 if(epoch>=3) {
  uint32_t *c=&sc->sc_repeat54_status[32];
  r[43]=c[13];r[44]=c[9];r[45]=c[10];r[46]=c[11];r[47]=c[12];
 }
#endif
out:
 r[3]=(uint32_t)error;

 return error;
}

static int
fthd_start61_retained(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_start61_status;
 KERNEL_ASSERT_LOCKED();if(!r[22])return 0;
 if(!r[7] || sc->sc_session124!=r[4] || sc->sc_dq153_generation!=r[6] ||
     sc->sc_pool146_retired_count!=r[5])return EBUSY;
 for(unsigned int i=0;i<4;i++)if(sc->sc_retired_serial[i]!=sc->sc_start61_serial[i])return EBUSY;
 return 0;
}

static int
fthd_start61_audit(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_start61_status;int error;
 KERNEL_ASSERT_LOCKED();r[8]++;
 if(!r[22] || fthd_start61_retained(sc)){r[10]=r[3]=EBUSY;return EBUSY;}
 r[9]=sc->sc_session124==1?1U:2U;
 r[13]=sc->sc_submit116[0];r[14]=sc->sc_submit116[1];r[15]=sc->sc_done116[0];r[16]=sc->sc_done116[1];r[17]=sc->sc_queue112_produced;
 /* Caller has already proved real STOP7, workers stopped, IRQ disabled and
  * both buffers returned. audit129 includes the original common boundary. */
 error=r[9]==1?fthd_boundary123(sc):fthd_audit129(sc);
 if(!error && fthd_start61_retained(sc))error=EBUSY;
 r[10]=r[3]=(uint32_t)error;r[11]=!error;r[24]=2;

 return error;
}

static int
fthd_start61_release_lat70_impl(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_start61_status;
 KERNEL_ASSERT_LOCKED();if(!r[22])return 0;
 if(sc->sc_active56_status[2]!=6 || fthd_start61_retained(sc))return EBUSY;
 r[22]=0;r[23]++;r[24]=6;return 0;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_start61_release(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat70_transition(sc,11);
 int error=fthd_start61_release_lat70_impl(sc);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}

static int
fthd_start61_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t r[64];KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 if(!sc || !sc->sc_run110_registered)return ENXIO;
 memcpy(r,sc->sc_start61_status,sizeof(r));r[0]=0x53543631U;r[1]=1;
 r[32]=sc->sc_active56_status[2];r[33]=sc->sc_session124;r[34]=sc->sc_dq153_generation;
 r[35]=sc->sc_pool146_retired_count;r[36]=sc->sc_pool145_count;r[37]=r[22]&&!fthd_start61_retained(sc);
 r[38]=sc->sc_video119_open;r[39]=sc->sc_active56_status[8];r[40]=sc->sc_active56_status[9];r[41]=sc->sc_stop107_completed;
 if(sc->sc_active56_engine)r[42]=sc->sc_active56_engine->sc_session124;
 return sysctl_rdstruct(oldp,oldlenp,NULL,r,sizeof(r));
}
#endif /* FTHD_START61 */

/* ACTIVE56: stable V4L2 frontend, one fresh native hardware engine after S3.
 * No frontend copy/reset, user-page reclaim, synthetic DONE, or DMA reuse.
 * Original first-epoch admission; START61 also proves cold Chrome epoch2.
 * Resources retained until reboot.
 */
#ifdef FTHD_ACTIVE56
static int
fthd_active56_paused(struct facetimehd_softc *sc)
{
 return sc->sc_active56_status[2]>=1 && sc->sc_active56_status[2]<=4;
}

static void
fthd_active56_fail(struct facetimehd_softc *sc,int error)
{
 uint32_t *q=sc->sc_active56_status;
 KERNEL_ASSERT_LOCKED();
 q[2]=7;q[3]=(uint32_t)(error?error:EIO);
#ifdef FTHD_ACTIVE57
 sc->sc_repeat57_status[3]=q[3];
#endif

 sc->sc_mmap154_error=(int)q[3];sc->sc_mmap154_eof=1;
 /* Do not modify a still-running old worker's execution state. */
 if(!sc->sc_worker133 && !sc->sc_pending131) {
  sc->sc_run110_state=5;sc->sc_run110_error=(int)q[3];
 }
 fthd_notify121(sc);
}

static void
fthd_active56_save_pages(struct facetimehd_softc *sc)
{
 sc->sc_active56_page_count = sc->sc_pool145_count;
 memcpy(sc->sc_active56_pages, sc->sc_pool145, sizeof(sc->sc_pool145));
}

static int
fthd_active56_same_pages(struct facetimehd_softc *sc)
{
 unsigned int i, count = sc->sc_active56_page_count;
 if ((count != 2 && count != 3) || count != sc->sc_pool145_count)
  return 0;
 for (i = 0; i < 4; i++)
  if ((sc->sc_pool145[i] != NULL) != (i < count) ||
      sc->sc_pool145[i] != sc->sc_active56_pages[i])
   return 0;
 return 1;
}

static int
fthd_active56_front(struct facetimehd_softc *sc)
{
 uint32_t *q=sc->sc_active56_status;
 const unsigned int count = sc->sc_active56_page_count;
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_START61
 if(fthd_start61_retained(sc))return EBUSY;
#endif
 if(!sc->sc_video119_open || sc->sc_meta54_status[2]!=3 || q[30] ||
     !sc->sc_mmap151_mode || !sc->sc_stream152_started || sc->sc_stream152_stopping ||
     sc->sc_video120_busy || sc->sc_pool145_busy || !fthd_active56_same_pages(sc) ||
     sc->sc_pool146_exposed != (1U << count) - 1 || sc->sc_dq153_generation!=q[9] ||
     sc->sc_session124!=q[8] || sc->sc_mmap151_error || sc->sc_mmap154_error ||
     sc->sc_queue147_count > count || sc->sc_done149_count > count - sc->sc_queue147_count ||
     (sc->sc_queue147_mask&sc->sc_done149_mask) ||
     ((sc->sc_queue147_mask|sc->sc_done149_mask)&~((1U << count) - 1)))return EBUSY;
 return 0;
}

/* Interrupt root is never freed. Publish route only while both engines are
 * fenced, under the original IRQ mutex. The target has its own initialized
 * mutex and stays allocated until reboot. IRQ readers use the same lock. */
static struct facetimehd_softc *
fthd_active56_irq(struct facetimehd_softc *root)
{
 struct facetimehd_softc *target;
 mtx_enter(&root->sc_probe135_mtx);
 target=root->sc_active56_irq;
 mtx_leave(&root->sc_probe135_mtx);
 return target?target:root;
}

/* Before CH_START on the new engine: full old/new physical page separation.
 * Old DMA remains loaded and retained; user CPU pages stay on the frontend. */
static int
fthd_active56_gate(struct facetimehd_softc *engine)
{
 struct facetimehd_softc *sc=engine->sc_active56_front;
 uint32_t *q;unsigned int i,j;
 KERNEL_ASSERT_LOCKED();if(!sc)return 0;q=sc->sc_active56_status;
 if(q[2]!=4 || q[3] || !q[5] || !q[6] || !q[7] || q[18]!=7 ||
     sc->sc_active56_engine!=engine || sc->sc_active56_irq!=engine ||
     fthd_active56_front(sc) || sc->sc_worker133 || sc->sc_pending131 ||
     !sc->sc_dma86 || !sc->sc_dma86_ready || !sc->sc_live111 ||
     !engine->sc_dma86 || !engine->sc_dma86_ready || !engine->sc_live111 ||
     sc->sc_dma86==engine->sc_dma86 || sc->sc_live111==engine->sc_live111 ||
     engine->sc_pool145_count || engine->sc_pool146_exposed ||
     engine->sc_video119_child || engine->sc_pc!=sc->sc_pc || engine->sc_tag!=sc->sc_tag ||
     engine->sc_dmat!=sc->sc_dmat || engine->sc_memh!=sc->sc_memh ||
     engine->sc_fwh!=sc->sc_fwh || engine->sc_isph!=sc->sc_isph)return EBUSY;
 for(i=0;i<2;i++) {
  if(!engine->sc_dma86->buf[i].loaded || !engine->sc_dma86->buf[i].map ||
      !engine->sc_dma86->buf[i].kva || !sc->sc_dma86->buf[i].loaded)return EBUSY;
  for(j=0;j<2;j++)
   if(engine->sc_dma86->buf[i].map==sc->sc_dma86->buf[j].map ||
       engine->sc_dma86->buf[i].kva==sc->sc_dma86->buf[j].kva)return EBUSY;
 }
 for(i=0;i<2*FTHD85_PAGES;i++)for(j=0;j<2*FTHD85_PAGES;j++)
  if(engine->sc_dma86->pages[i]==sc->sc_dma86->pages[j])return EBUSY;
 q[19]=q[20]=1;
#ifdef FTHD_ACTIVE57
 return fthd_repeat57_gate(engine);
#else
 return 0;
#endif
}

/* Called at the original POST-complete host snapshot publication point.
 * Reuse the frontend's original camera151 owner transitions and policy check.
 * There is no pointer held across a sleep or a user copyout here. */
static void
fthd_active56_push(struct facetimehd_softc *engine)
{
 struct facetimehd_softc *sc=engine->sc_active56_front;uint32_t *q;uint64_t seq;
 KERNEL_ASSERT_LOCKED();if(!sc)return;q=sc->sc_active56_status;
#ifdef FTHD_ACTIVE57
 if(sc->sc_repeat57_status[5] && q[2]==1){engine->sc_stop118_requested=1;return;}
#endif

 if(q[30] || !sc->sc_video119_open || sc->sc_stream152_stopping) {
  engine->sc_stop118_requested=1;return;
 }
 if((q[2]!=4 && q[2]!=5) || q[3] || !q[19] || !q[20] ||
     !engine->sc_native54_status[31] || fthd_active56_front(sc))goto fail;
 seq=(uint64_t)q[10]+engine->sc_live111->hdr[1];
 if(!engine->sc_live111->hdr[1] || seq>0xffffffffU ||
     seq!=(uint64_t)sc->sc_queue112_produced+1)goto fail;
 q[2]=5;
 memcpy(sc->sc_live111,engine->sc_live111,sizeof(*sc->sc_live111));
 sc->sc_live111->hdr[1]=(uint32_t)seq;
 sc->sc_dma173_us=engine->sc_dma173_us;sc->sc_dma173_count=engine->sc_dma173_count;
 sc->sc_run110_state=3;sc->sc_run110_error=0;
 fthd_push112(sc);q[21]++;
#ifdef FTHD_REOPEN58
 if(sc->sc_open58_status[9]) {
  ++sc->sc_open58_status[11];
 }
#endif

#ifdef FTHD_ACTIVE57
 {uint32_t *r=sc->sc_repeat57_status;
  if(r[12]==0) {
   if(!r[2] || r[11]!=r[2]-1){engine->sc_stop118_requested=1;fthd_active56_fail(sc,EIO);return;}
   r[11]=r[2];
  }
  r[12]++;r[13]=q[21];
 }
#endif

 if(sc->sc_mmap151_error)goto fail;
 return;
fail:
 engine->sc_stop118_requested=1;fthd_active56_fail(sc,EIO);
}

static void
fthd_active56_complete(struct facetimehd_softc *engine,int error)
{
 struct facetimehd_softc *sc=engine->sc_active56_front;
 KERNEL_ASSERT_LOCKED();if(!sc)return;
#ifdef FTHD_ACTIVE57
 if(!error && sc->sc_repeat57_status[5] && sc->sc_active56_status[2]==1) {
  sc->sc_run110_state=4;sc->sc_run110_error=0;fthd_notify121(sc);wakeup(sc);return;
 }
#endif

 if(error || !sc->sc_active56_status[30])fthd_active56_fail(sc,error?error:EIO);
 else {
  sc->sc_active56_status[2]=6;
  sc->sc_run110_state=4;sc->sc_run110_error=0;
  fthd_notify121(sc);
 }
 wakeup(sc);
}

static int
fthd_active56_stop_lat70_impl(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *engine=sc->sc_active56_engine;uint64_t deadline;int error;
 KERNEL_ASSERT_LOCKED();sc->sc_active56_status[30]=1;
 if(sc->sc_active56_status[2]<4)return 0; /* close cancels preparing S3 */
 if(!engine)return EIO;
 engine->sc_stop118_requested=1;
 deadline=fthd_clock116()+60000000000ULL;
 while(engine->sc_worker133 || engine->sc_pending131 ||
     engine->sc_run110_state==2 || engine->sc_run110_state==3
#ifdef FTHD_ACTIVE57
     || !sc->sc_repeat57_status[6]
#endif
     ) {
  engine->sc_stop118_requested=1;
  if(fthd_clock116()>=deadline)return ETIMEDOUT;
  error=tsleep_nsec(sc,PWAIT,"fthd56off",100000000ULL);
  if(error && error!=EWOULDBLOCK)return error;
 }
 if(engine->sc_run110_state!=4 || engine->sc_run110_error ||
     engine->sc_stop107_completed!=7 || !engine->sc_irq102_disable_ok ||
     !engine->sc_stop118_observed || !engine->sc_stop118_drained ||
     engine->sc_submit116[0]!=engine->sc_done116[0] ||
     engine->sc_submit116[1]!=engine->sc_done116[1] ||
     engine->sc_submit116[0]+engine->sc_submit116[1]!=engine->sc_requeue108_returned)return EIO;
#ifdef FTHD_START61
 if((error=fthd_start61_release(sc))!=0)return error;
#endif
 sc->sc_active56_status[23]=7;sc->sc_active56_status[24]=1;
 return 0;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_active56_stop(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat70_transition(sc,8);
 int error=fthd_active56_stop_lat70_impl(sc);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}

#ifdef FTHD_IO59
/* Keep the stopped engine and VM leases intact across a closed-device sleep.
 * Rebuild the engine only after normal admission supplies a new queued pool. */
static int
fthd_closed58_activate(struct facetimehd_softc *sc, int act)
{
 struct facetimehd_softc *e = sc->sc_active56_engine;
 uint32_t *r = sc->sc_open58_status;
 int error;

 switch (act) {
 case DVACT_QUIESCE:
  if (sleep_mode != SLEEP_SUSPEND || sc->sc_closed58_phase != CLOSED58_IDLE ||
      sc->sc_meta54_status[2] || sc->sc_video119_open || sc->sc_worker133 ||
      sc->sc_pending131 || sc->sc_pool145_count || sc->sc_pool146_exposed ||
      sc->sc_video120_busy || sc->sc_pool145_busy || sc->sc_dq153_busy ||
      sc->sc_mmap151_mode || sc->sc_stream152_started || sc->sc_stream152_stopping ||
      sc->sc_queue147_count || sc->sc_queue147_mask || sc->sc_done149_count ||
      sc->sc_done149_mask || sc->sc_io59_status[4] || r[9] || r[2] != r[21] ||
      sc->sc_active56_status[3] || sc->sc_repeat57_status[3] ||
      sc->sc_repeat57_status[2] == UINT32_MAX ||
      sc->sc_repeat57_status[11] != sc->sc_repeat57_status[2])
   return EBUSY;
  if ((error = fthd_open58_engine_idle(sc, 0)) != 0)
   return error;
  if ((error = fthd_recover54_hw(e, sc->sc_closed58_reset_pending)) != 0)
   return error;
  sc->sc_closed58_phase = CLOSED58_QUIESCED;
  error = config_activate_children(&sc->sc_dev, act);
  if (error)
   sc->sc_closed58_phase = CLOSED58_IDLE;
  return error;
 case DVACT_SUSPEND:
  if (sc->sc_closed58_phase != CLOSED58_QUIESCED)
   return EBUSY;
  error = config_activate_children(&sc->sc_dev, act);
  if (!error)
   sc->sc_closed58_phase = CLOSED58_SUSPENDED;
  return error;
 case DVACT_RESUME:
  if (sc->sc_closed58_phase == CLOSED58_SUSPENDED)
   sc->sc_closed58_phase = CLOSED58_RESUMED;
  return config_activate_children(&sc->sc_dev, act);
 case DVACT_WAKEUP:
  error = config_activate_children(&sc->sc_dev, act);
  if (!error && sc->sc_closed58_phase == CLOSED58_RESUMED) {
   error = fthd_recover54_hw(e, 1);
   if (!error) {
    sc->sc_closed58_reset_pending = 1;
   } else if (!sc->sc_closed58_reset_pending) {
    /* Unwind before S3 can leave the old engine intact. */
    error = fthd_recover54_hw(e, 0);
    if (!error)
     error = e->sc_session124 == 1 ? fthd_boundary123(e) : fthd_audit129(e);
   }
  } else if (!error && sc->sc_closed58_phase == CLOSED58_SUSPENDED)
   error = EIO;
  sc->sc_closed58_phase = CLOSED58_IDLE;
  if (error) {
   fthd_active56_fail(sc, error);
  }
  return 0;
 default:
  return config_activate_children(&sc->sc_dev, act);
 }
}
#endif

static int
fthd_active56_activate(struct device *self,int act)
{
 struct facetimehd_softc *sc=(struct facetimehd_softc *)self,*engine,*boot=sc->sc_boot54;
 uint32_t *q=sc->sc_active56_status;uint64_t deadline;int error;
 const size_t lock=__builtin_offsetof(struct facetimehd_softc,sc_probe135_mtx);
 const size_t after=lock+sizeof(sc->sc_probe135_mtx);
 KERNEL_ASSERT_LOCKED();
#ifdef FTHD_IO59
 if (q[2] == 6)
  return fthd_closed58_activate(sc, act);
#endif
 switch(act) {
 case DVACT_QUIESCE:
#ifdef FTHD_ACTIVE57
  if(q[2]==5)return fthd_repeat57_quiesce(sc);
#endif

  if(q[2] || sleep_mode!=SLEEP_SUSPEND || sc->sc_auto55_status[2] ||
      sc->sc_park54 || sc->sc_pm54_status[2] || sc->sc_recover54_status[3] ||
      !boot || boot==sc || sc->sc_active56_engine || !sc->sc_ih134 ||
#ifndef FTHD_START61
      sc->sc_session124!=1 ||
#endif
      !sc->sc_worker133 || sc->sc_pending131 ||
      sc->sc_run110_state!=3 || sc->sc_stop107_attempted || sc->sc_stop118_requested ||
      sc->sc_run110_error!=EIO ||
      !(sc->sc_read_prefix ? sc->sc_mmap54_status[58] : sc->sc_first54_status[58]) ||
      !sc->sc_native54_status[31] || !sc->sc_dq153_completed ||
#ifndef FTHD_START61
      sc->sc_pool146_retired_count ||
#endif
      !sc->sc_dma86 || !sc->sc_live111)return EBUSY;
#ifdef FTHD_START61
  if((error=fthd_start61_source(sc))!=0)return error;
#endif
  q[9]=sc->sc_dq153_generation;q[8]=sc->sc_session124;
  fthd_active56_save_pages(sc);
  if(fthd_active56_front(sc))return EBUSY;
  engine=malloc(sizeof(*engine),M_DEVBUF,M_NOWAIT);
  if(!engine)return ENOMEM;
  memcpy(engine,boot,lock);mtx_init(&engine->sc_probe135_mtx,IPL_BIO);
  memcpy((char *)engine+after,(char *)boot+after,sizeof(*engine)-after);
  engine->sc_active56_front=sc;engine->sc_video119_child=NULL;
  engine->sc_video119_open=1;sc->sc_active56_engine=engine;
#ifdef FTHD_ACTIVE57
  sc->sc_repeat57_status[0]=0x41503537U;sc->sc_repeat57_status[1]=1;
  sc->sc_repeat57_status[2]=1;sc->sc_repeat57_status[9]=1;
  sc->sc_repeat57_status[16]=q[9];
#endif

  q[0]=0x41503536U;q[1]=1;q[2]=1;q[3]=0;
  q[11]=sc->sc_dq153_completed;q[12]=sc->sc_mmap151_published;
  q[13]=(uint32_t)sc->sc_last162_us;q[14]=(uint32_t)(sc->sc_last162_us>>32);
  sc->sc_stop118_requested=1;fthd_video150_notify(sc);
  deadline=fthd_clock116()+15000000000ULL;
  while(sc->sc_worker133 || sc->sc_pending131) {
   if(fthd_clock116()>=deadline){error=ETIMEDOUT;goto failed;}
   error=tsleep_nsec(sc,PWAIT,"fthd56pause",100000000ULL);
   if(error && error!=EWOULDBLOCK)goto failed;
  }
  if(fthd_active56_front(sc) || sc->sc_run110_state!=4 || sc->sc_run110_error ||
      sc->sc_stop107_completed!=7 || !sc->sc_irq102_disable_ok ||
      !sc->sc_stop118_observed || !sc->sc_stop118_drained ||
      sc->sc_probe135_armed || sc->sc_irq136_active ||
      sc->sc_submit116[0]!=sc->sc_done116[0] || sc->sc_submit116[1]!=sc->sc_done116[1]) {
   error=EIO;goto failed;
  }
#ifdef FTHD_START61
  if((error=fthd_start61_audit(sc))!=0)goto failed;
#else
  if((error=fthd_boundary123(sc))!=0)goto failed;
#endif
  q[10]=sc->sc_queue112_produced;q[18]=7;
  if((error=config_activate_children(self,act))!=0)goto failed;
  q[2]=2;

  return 0;
 case DVACT_SUSPEND:
  if(q[2]!=2 || fthd_active56_front(sc))return EBUSY;
  error=config_activate_children(self,act);if(error)return error;
#ifdef FTHD_START61
  sc->sc_start61_status[18]++;sc->sc_start61_status[24]=3;
#endif
  q[5]=1;q[2]=3;return 0;
 case DVACT_RESUME:
  if(q[2]==3)q[6]=1;
#ifdef FTHD_START61
  if(q[2]==3){sc->sc_start61_status[19]++;sc->sc_start61_status[24]=4;}
#endif
  return config_activate_children(self,act);
 case DVACT_WAKEUP:
  error=config_activate_children(self,act);if(error)goto failed;
  if(q[2]!=3 || !q[5] || !q[6] || fthd_active56_front(sc)) {error=ECANCELED;goto failed;}
#ifdef FTHD_START61
  if(sc->sc_start61_status[20]++==0) {
   sc->sc_start61_status[21]=sc->sc_start61_status[22] && !fthd_start61_retained(sc);
   sc->sc_start61_status[29]=sc->sc_dq153_generation;
  }
  sc->sc_start61_status[24]=5;
#endif
  if((error=fthd_recover54_hw(sc,1))!=0)goto failed;
  q[7]=1;q[2]=4;engine=sc->sc_active56_engine;
#ifdef FTHD_ACTIVE57
  if(sc->sc_repeat57_status[2]>1 && (error=fthd_repeat57_reset(sc))!=0)goto failed;
  sc->sc_repeat57_status[10]++;sc->sc_repeat57_status[17]++;
  sc->sc_repeat57_status[6]=0;
#endif

  if(!engine || engine->sc_dma86 || engine->sc_live111 || engine->sc_session124 ||
      !engine->sc_fw_pending || engine->sc_run110_state!=1) {error=EIO;goto failed;}
  fthd_retire129();
  mtx_enter(&sc->sc_probe135_mtx);sc->sc_active56_irq=engine;mtx_leave(&sc->sc_probe135_mtx);
  error=fthd_queue132(engine,1,1);
  if(error) {
#ifdef FTHD_ACTIVE57
   /* queue132 returned a create error: no worker owns pending131. */
   engine->sc_pending131=0;sc->sc_repeat57_status[6]=1;
#endif
   goto failed;
  }

  return 0;
 default:
  return config_activate_children(self,act);
 }
failed:
 fthd_active56_fail(sc,error);

 /* WAKEUP errors must not prevent later devices (notably VMM) unwinding. */
 return act==DVACT_WAKEUP?0:error;
}

static int
fthd_active56_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t q[64];struct facetimehd_softc *engine=sc->sc_active56_engine;
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 memcpy(q,sc->sc_active56_status,sizeof(q));q[0]=0x41503536U;q[1]=1;
 q[31]=sc->sc_video119_open;q[32]=sc->sc_dq153_generation;q[33]=sc->sc_pool145_count;
 q[34]=sc->sc_pool146_exposed;q[35]=sc->sc_dq153_completed;
 q[36]=sc->sc_mmap151_published;q[37]=sc->sc_mmap151_source;
 q[38]=sc->sc_done149_count;q[39]=sc->sc_queue147_count;q[40]=sc->sc_worker133;
 q[41]=sc->sc_pending131;q[42]=sc->sc_run110_state;q[43]=sc->sc_mmap154_error;
 q[44]=fthd_active56_same_pages(sc);
 if(engine) {
  q[45]=engine->sc_run110_state;q[46]=engine->sc_run110_error;q[47]=engine->sc_worker133;
  q[48]=engine->sc_pending131;q[49]=engine->sc_stop107_completed;
  q[50]=engine->sc_irq102_disable_ok;q[51]=engine->sc_queue112_produced;
  q[52]=engine->sc_submit116[0];q[53]=engine->sc_submit116[1];
  q[54]=engine->sc_done116[0];q[55]=engine->sc_done116[1];
  q[56]=engine->sc_native54_status[5];q[57]=engine->sc_native54_status[31];
 }
 q[58]=sc->sc_pool146_retired_count;
 return sysctl_rdstruct(oldp,oldlenp,NULL,q,sizeof(q));
}
#endif /* FTHD_ACTIVE56 */

/* REPEAT57: one reusable native engine; never reset the V4L2 frontend.
 * The manager owns persistent DMA and nine private CPU snapshots. Reuse is
 * permitted only after full STOP/worker completion and a new S3 reset proof.
 */
#ifdef FTHD_ACTIVE57
static int
fthd_repeat57_cache(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *e=sc->sc_active56_engine;unsigned int i,j;
 if(!e || e->sc_active56_front!=sc || !sc->sc_reuse57_dma ||
     !sc->sc_reuse57_live || sc->sc_reuse57_dma==sc->sc_dma86 ||
     sc->sc_reuse57_live==sc->sc_live111)return EBUSY;
 for(i=0;i<8;i++) {
  if(sc->sc_reuse57_live==sc->sc_queue112[i] ||
      !sc->sc_reuse57_queue[i] || sc->sc_reuse57_queue[i]==sc->sc_reuse57_live ||
      sc->sc_reuse57_queue[i]==sc->sc_live111)return EBUSY;
  for(j=0;j<8;j++)if(sc->sc_reuse57_queue[i]==sc->sc_queue112[j])return EBUSY;
  for(j=0;j<i;j++)if(sc->sc_reuse57_queue[i]==sc->sc_reuse57_queue[j])return EBUSY;
 }
 for(i=0;i<2;i++) {
  struct fthd_dma85_buf *b=&sc->sc_reuse57_dma->buf[i];
  if(!b->loaded || !b->mapped || !b->allocated || !b->created || !b->map || !b->kva)return EBUSY;
 }
 return 0;
}

static int
fthd_repeat57_gate(struct facetimehd_softc *e)
{
 struct facetimehd_softc *sc=e->sc_active56_front;uint32_t *r=sc->sc_repeat57_status;
 if(r[3] || !r[2] || r[10]!=r[2] || r[17]!=r[2])return EBUSY;
 if(r[2]==1) {
  if(sc->sc_reuse57_dma || sc->sc_reuse57_live || r[7] || r[8])return EBUSY;
  sc->sc_reuse57_dma=e->sc_dma86;sc->sc_reuse57_live=e->sc_live111;
  for(unsigned int i=0;i<8;i++)sc->sc_reuse57_queue[i]=e->sc_queue112[i];
  r[18]=9;r[19]=1;
 }
 if(fthd_repeat57_cache(sc) || sc->sc_reuse57_dma!=e->sc_dma86 ||
     sc->sc_reuse57_live!=e->sc_live111 || r[7]!=r[2]-1 || r[8]!=r[2]-1)return EBUSY;
 for(unsigned int i=0;i<8;i++)if(sc->sc_reuse57_queue[i]!=e->sc_queue112[i])return EBUSY;
 return 0;
}

static int
fthd_repeat57_snapshots(struct facetimehd_softc *e)
{
 struct facetimehd_softc *sc=e->sc_active56_front;uint32_t *r=sc->sc_repeat57_status;
 KERNEL_ASSERT_LOCKED();
 if(r[2]<2 || r[3] || sc->sc_active56_status[2]!=4 ||
     r[10]!=r[2] || r[17]!=r[2] || r[8]!=r[2]-2 ||
     fthd_repeat57_cache(sc) || e!=sc->sc_active56_engine ||
     e->sc_live111 || e->sc_queue112_ready)return EBUSY;
 for(unsigned int i=0;i<8;i++)if(e->sc_queue112[i])return EBUSY;
 memset(sc->sc_reuse57_live,0,sizeof(*sc->sc_reuse57_live));
 e->sc_live111=sc->sc_reuse57_live;
 for(unsigned int i=0;i<8;i++) {
  memset(sc->sc_reuse57_queue[i],0,sizeof(*sc->sc_reuse57_queue[i]));
  e->sc_queue112[i]=sc->sc_reuse57_queue[i];
 }
 r[8]++;return 0;
}

static int
fthd_repeat57_dma(struct facetimehd_softc *e)
{
 struct facetimehd_softc *sc=e->sc_active56_front;uint32_t *r=sc->sc_repeat57_status;
 struct fthd_dma85_probe *p=sc->sc_reuse57_dma;unsigned int i;
 KERNEL_ASSERT_LOCKED();
 if(r[2]<2 || r[3] || sc->sc_active56_status[2]!=4 ||
     r[10]!=r[2] || r[17]!=r[2] || r[7]!=r[2]-2 || r[8]!=r[2]-1 ||
     fthd_repeat57_cache(sc) || e!=sc->sc_active56_engine ||
     e->sc_dma86 || e->sc_dma86_ready || !e->sc_dma85_attempted)return EBUSY;
 for(i=0;i<2;i++)
  if(p->first_index[i]!=e->sc_cam26_base+i*FTHD85_PAGES ||
      p->pte_offset[i]!=0x9000+p->first_index[i]*4 ||
      p->isp_address[i]!=0xc0000000U+p->first_index[i]*4096)return EIO;
 /* Original s2_map87 revalidates loaded DMA segments/pages and writes PTEs.
  * Original capture88 alone zeros and PRE-syncs before each publication. */
 e->sc_dma86=p;e->sc_dma86_ready=1;r[7]++;

 return 0;
}

static void
fthd_repeat57_finished(struct facetimehd_softc *e)
{
 struct facetimehd_softc *sc=e->sc_active56_front;
 KERNEL_ASSERT_LOCKED();if(!sc)return;
 sc->sc_repeat57_status[6]=1;wakeup(sc);
}

static int
fthd_repeat57_reset(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *e=sc->sc_active56_engine,*boot=sc->sc_boot54;
 uint32_t *r=sc->sc_repeat57_status;
 const size_t lock=__builtin_offsetof(struct facetimehd_softc,sc_probe135_mtx);
 const size_t after=lock+sizeof(e->sc_probe135_mtx);
 KERNEL_ASSERT_LOCKED();
 if(!e || !boot || r[2]<2 || r[3] || !r[6] || r[10]!=r[2]-1 ||
     r[17]!=r[2]-1 || r[7]!=r[2]-2 || r[8]!=r[2]-2 ||
     r[9]!=1 || r[18]!=9 || r[19]!=1 || fthd_repeat57_cache(sc) ||
     sc->sc_active56_status[2]!=4 || !sc->sc_active56_status[7] ||
     e->sc_worker133 || e->sc_pending131 || e->sc_run110_state!=4 || e->sc_run110_error ||
     e->sc_dma86!=sc->sc_reuse57_dma || e->sc_live111!=sc->sc_reuse57_live)return EBUSY;
 for(unsigned int i=0;i<8;i++)if(e->sc_queue112[i]!=sc->sc_reuse57_queue[i])return EBUSY;
 mtx_enter(&e->sc_probe135_mtx);
 if(e->sc_probe135_armed || e->sc_irq136_active){mtx_leave(&e->sc_probe135_mtx);return EBUSY;}
 /* Keep the actual mutex, including its current lock state. No other engine
  * object is published, and no pointer owned by the frontend is overwritten. */
 memcpy(e,boot,lock);memcpy((char *)e+after,(char *)boot+after,sizeof(*e)-after);
 e->sc_active56_front=sc;e->sc_video119_child=NULL;e->sc_video119_open=1;
 mtx_leave(&e->sc_probe135_mtx);
 return 0;
}

static int
fthd_repeat57_quiesce(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *e=sc->sc_active56_engine;
 uint32_t *q=sc->sc_active56_status,*r=sc->sc_repeat57_status;
 uint64_t deadline;int error;
 KERNEL_ASSERT_LOCKED();
 if(sleep_mode!=SLEEP_SUSPEND || q[2]!=5 || q[3] || r[3] || !r[2] ||
     r[2]==0xffffffffU || r[11]!=r[2] || r[9]!=1 ||
     sc->sc_active56_irq!=e || fthd_active56_front(sc) || fthd_repeat57_cache(sc) ||
     sc->sc_worker133 || sc->sc_pending131 || !e->sc_worker133 || e->sc_pending131 ||
     e->sc_run110_state!=3 || e->sc_run110_error!=EIO ||
#ifdef FTHD_REOPEN58
     e->sc_session124<1 || e->sc_session124>FTHD131_SESSIONS ||
#else
     e->sc_session124!=1 ||
#endif
     e->sc_stop118_requested || e->sc_stop107_attempted || !e->sc_native54_status[31])return EBUSY;
 r[2]++;r[5]=1;r[6]=0;r[12]=0;
 q[2]=1;q[5]=q[6]=q[7]=0;q[18]=q[19]=q[20]=0;
 q[11]=sc->sc_dq153_completed;q[12]=sc->sc_mmap151_published;
 q[13]=(uint32_t)sc->sc_last162_us;q[14]=(uint32_t)(sc->sc_last162_us>>32);
 e->sc_stop118_requested=1;fthd_video150_notify(sc);
 deadline=fthd_clock116()+15000000000ULL;
 while(e->sc_worker133 || e->sc_pending131 || !r[6]) {
  if(fthd_clock116()>=deadline){error=ETIMEDOUT;goto failed;}
  error=tsleep_nsec(sc,PWAIT,"fthd57pause",100000000ULL);
  if(error && error!=EWOULDBLOCK)goto failed;
 }
 if(q[3] || r[3] || fthd_active56_front(sc) || e->sc_run110_state!=4 || e->sc_run110_error ||
     e->sc_stop107_completed!=7 || !e->sc_irq102_disable_ok ||
     !e->sc_stop118_observed || !e->sc_stop118_drained || e->sc_probe135_armed || e->sc_irq136_active ||
     e->sc_submit116[0]!=e->sc_done116[0] || e->sc_submit116[1]!=e->sc_done116[1] ||
     (uint64_t)e->sc_submit116[0]+e->sc_submit116[1]!=e->sc_requeue108_returned ||
     (uint64_t)e->sc_requeue108_returned+2!=e->sc_queue112_produced) {error=EIO;goto failed;}
#ifdef FTHD_REOPEN58
 error=e->sc_session124==1?fthd_boundary123(e):fthd_audit129(e);if(error)goto failed;
#else
 if((error=fthd_boundary123(e))!=0)goto failed;
#endif
 q[10]=sc->sc_queue112_produced;q[18]=7;r[14]=e->sc_queue112_produced;r[15]=q[10];
 error=config_activate_children(&sc->sc_dev,DVACT_QUIESCE);if(error)goto failed;
 r[5]=0;q[2]=2;

 return 0;
failed:
 r[3]=(uint32_t)error;fthd_active56_fail(sc,error);return error;
}

static int
fthd_repeat57_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t r[64];
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 memcpy(r,sc->sc_repeat57_status,sizeof(r));r[0]=0x41503537U;r[1]=1;
 r[32]=sc->sc_active56_status[2];r[33]=sc->sc_dq153_generation;
 r[34]=sc->sc_active56_status[9];r[35]=fthd_active56_same_pages(sc);
 r[36]=sc->sc_active56_status[21];r[37]=sc->sc_dq153_completed;
 return sysctl_rdstruct(oldp,oldlenp,NULL,r,sizeof(r));
}
#endif /* FTHD_ACTIVE57 */

/* OPEN58: metadata remains cheap; real REQBUFS admission protects old VM
 * pages, then STREAMON uses the existing retained native restart/cookie path.
 * No full device reset, frontend copy or manual checkpoint on warm reopen.
 */
#ifdef FTHD_REOPEN58
#ifndef FTHD_VM157
#error OPEN58 requires the VM157 object/admission lease
#endif
static int
fthd_open58_engine_idle(struct facetimehd_softc *sc,int queued)
{
 struct facetimehd_softc *e=sc->sc_active56_engine;
 KERNEL_ASSERT_LOCKED();
 if(!e || sc->sc_active56_irq!=e || fthd_repeat57_cache(sc) ||
     e->sc_active56_front!=sc || !e->sc_video119_open || !e->sc_video120_active ||
     !e->sc_stream122 || e->sc_video119_child || e->sc_pool145_count ||
     e->sc_session124<1 || e->sc_session124>=FTHD131_SESSIONS || e->sc_run110_error ||
     !e->sc_native54_status[5] || e->sc_native54_status[4] || !e->sc_native54_status[31] ||
     !e->sc_dma86_ready || e->sc_dma86!=sc->sc_reuse57_dma || e->sc_live111!=sc->sc_reuse57_live ||
     e->sc_stop107_completed!=7 || !e->sc_irq102_disable_ok || e->sc_irq102_on || e->sc_irq102_masked ||
     !e->sc_stop118_requested || !e->sc_stop118_observed || !e->sc_stop118_drained ||
     e->sc_probe135_armed || e->sc_irq136_active || e->sc_submit116[0]!=e->sc_done116[0] ||
     e->sc_submit116[1]!=e->sc_done116[1] ||
     (uint64_t)e->sc_submit116[0]+e->sc_submit116[1]!=e->sc_requeue108_returned ||
     (uint64_t)e->sc_requeue108_returned+2!=e->sc_queue112_produced)return EBUSY;
 for(unsigned int i=0;i<8;i++)if(e->sc_queue112[i]!=sc->sc_reuse57_queue[i])return EBUSY;
 if(queued) {
  if(e->sc_run110_state!=2 || !e->sc_worker133 || e->sc_pending131!=e->sc_session124+1 ||
      sc->sc_repeat57_status[6])return EBUSY;
 } else if(e->sc_run110_state!=4 || e->sc_worker133 || e->sc_pending131 ||
     !sc->sc_repeat57_status[6])return EBUSY;
 return 0;
}

static int
fthd_open58_admit(struct facetimehd_softc *sc,int *size)
{
 uint32_t *r=sc->sc_open58_status,before[8],after[8];
 unsigned int n,freed,unit;int error=EBUSY;
 KERNEL_ASSERT_LOCKED();r[0]=0x4f503538U;r[1]=1;r[4]++;
 if(sc->sc_active56_status[2]!=6 || sc->sc_active56_status[3] || sc->sc_repeat57_status[3] ||
     r[9] || r[2]!=r[21] || sc->sc_meta54_status[2]!=2 || sc->sc_video119_open ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_run110_state!=4 || sc->sc_run110_error ||
     sc->sc_video120_busy || sc->sc_pool145_busy || sc->sc_dq153_busy ||
     sc->sc_pool145_count || sc->sc_pool146_exposed || sc->sc_mmap151_mode ||
     sc->sc_stream152_started || sc->sc_stream152_stopping ||
     sc->sc_queue147_count || sc->sc_queue147_mask || sc->sc_done149_count || sc->sc_done149_mask ||
     !sc->sc_video119_child || fthd_open58_engine_idle(sc,0))goto out;
 if(r[2]==0xffffffffU || sc->sc_dq153_generation>0xfffffffdU){error=EOVERFLOW;goto out;}
 n=sc->sc_pool146_retired_count;freed=sc->sc_vm157_freed;
 if(n>4){error=EIO;goto out;}
 unit=sc->sc_video119_child->dv_unit;udv_video157_status(unit,before);
 memcpy(&r[40],before,sizeof(before));r[20]=n;r[24]=r[26]=0;
 if(n) {
  r[5]++;error=fthd_reclaim157(sc);r[24]=(uint32_t)error;
  if(error && error!=EBUSY)goto out;
  if(error==EBUSY) {
   udv_video157_status(unit,after);
   /* Reserve the other two never-exposed slots if old mappings survive.
    * Never free/reuse those pages; four retired slots must wait for release. */
   if(n!=2 || sc->sc_pool146_retired_count!=2 || after[0]!=1 || !after[2] ||
       after[5] || after[6] || (!after[3] && !after[4]))goto out;
   r[23]++;
  } else r[6]++;
 }
 udv_video157_status(unit,after);memcpy(&r[48],after,sizeof(after));
 if(after[0]!=1 || !after[2] || after[6]){error=EIO;goto out;}
 r[25]=sc->sc_pool146_retired_count;r[26]=sc->sc_vm157_freed-freed;r[27]=after[7];
 if(sc->sc_pool146_retired_count>2){error=EBUSY;goto out;}
 r[2]++;r[3]=r[10]=r[11]=r[13]=r[17]=0;
 r[7]=sc->sc_active56_engine->sc_session124;r[8]=r[7]+1;
 sc->sc_video119_open=1;*size=fthd_frame_bytes(sc);error=0;

out:
 r[3]=(uint32_t)error;return error;
}

static int
fthd_open58_engine_gate_lat64_impl(struct facetimehd_softc *e,unsigned int stage)
{
 struct facetimehd_softc *sc;uint32_t *r;int error=EBUSY;
 if(!e || !e->sc_active56_front)return EBUSY;
 sc=e->sc_active56_front;r=sc->sc_open58_status;
 KERNEL_ASSERT_LOCKED();
 if((stage!=2 && stage!=3) || r[3] || r[2]!=r[21]+1 ||
     r[7]!=e->sc_session124 || r[8]!=e->sc_session124+1 ||
     sc->sc_meta54_status[2]!=3 || !sc->sc_video119_open ||
     sc->sc_worker133 || sc->sc_pending131 || sc->sc_video120_busy || sc->sc_pool145_busy ||
     sc->sc_pool145_count!=2 || sc->sc_pool146_exposed!=3 ||
     !sc->sc_pool145[0] || !sc->sc_pool145[1] || sc->sc_pool145[0]==sc->sc_pool145[1] ||
     sc->sc_queue147_count!=2 || sc->sc_queue147_mask!=3 || sc->sc_queue147_head ||
     sc->sc_queue147[0]!=0 || sc->sc_queue147[1]!=1 ||
     sc->sc_done149_count || sc->sc_done149_mask || sc->sc_done149_head ||
     sc->sc_mmap151_error || sc->sc_mmap154_error || sc->sc_stream152_stopping ||
     fthd_open58_engine_idle(sc,stage==3))goto out;
 if(stage==2) {
  if(r[9] || r[13] || sc->sc_active56_status[2]!=6 ||
      sc->sc_mmap151_mode || sc->sc_stream152_started)goto out;
 } else if(!r[9] || r[13]!=2 || sc->sc_active56_status[2]!=4 ||
     !sc->sc_mmap151_mode || !sc->sc_stream152_started || sc->sc_active56_status[30] ||
     fthd_active56_front(sc))goto out;
 error=fthd_recover54_hw(e,sc->sc_closed58_reset_pending);if(error)goto out;
 r[12]++;r[13]=stage;return 0;
out:
 r[3]=(uint32_t)error;return error;
}

static int
fthd_open58_engine_gate(struct facetimehd_softc *e,unsigned int stage)
{
 uint64_t seq=fthd_lat64_begin(e,3,stage,0);
 int error=fthd_open58_engine_gate_lat64_impl(e,stage);
 fthd_lat64_end(seq,error);return error;
}

static int
fthd_open58_streamon_lat64_impl(struct facetimehd_softc *sc)
{
 struct facetimehd_softc *e=sc->sc_active56_engine;uint32_t *r=sc->sc_open58_status,*q=sc->sc_active56_status;
 uint64_t start,now;int error;
 int reset = sc->sc_closed58_reset_pending;
 KERNEL_ASSERT_LOCKED();
 error=fthd_open58_engine_gate(e,2);if(error)goto failed;
 if (!reset) {
  error=e->sc_session124==1?fthd_boundary123(e):fthd_audit129(e);
  if(error)goto failed;
 }
 q[30]=0;q[10]=sc->sc_queue112_produced;q[9]=++sc->sc_dq153_generation;
 fthd_active56_save_pages(sc);
 sc->sc_mmap154_eof=sc->sc_mmap154_error=sc->sc_mmap151_error=0;
 sc->sc_mmap151_mode=sc->sc_stream152_started=1;q[2]=4;
 r[9]=1;r[10]=r[11]=0;r[14]=q[9];r[15]=sc->sc_dq153_completed;
 r[16]=sc->sc_mmap151_published;r[28]=sc->sc_queue112_produced;r[18]++;
 if (reset) {
  uint32_t *cycle = sc->sc_repeat57_status;

  cycle[2]++;
  cycle[12] = 0;
  q[19] = q[20] = 0;
  error = fthd_repeat57_reset(sc);
  if (error)
   goto failed;
  cycle[10]++;
  cycle[17]++;
  fthd_retire129();
  sc->sc_closed58_reset_pending = 0;
 }
 sc->sc_repeat57_status[6]=0;
 error=fthd_queue132(e,reset ? 1 : e->sc_session124+1,1);
 if(error){e->sc_pending131=0;sc->sc_repeat57_status[6]=1;goto failed;}
 start=fthd_clock116();
 for(;;) {
  now=fthd_clock116();r[17]=(uint32_t)((now-start)/1000000ULL);
  if(q[3] || r[3] || sc->sc_mmap151_error || sc->sc_mmap154_error){error=EIO;break;}
  if(!sc->sc_video119_open || q[30] || sc->sc_stream152_stopping){error=ECANCELED;break;}
  if((reset ? (q[2]==5 && q[19] && q[20]) : r[13]==3) && r[11] && sc->sc_mmap151_published>r[16]){r[10]=1;return 0;}
  if(now-start>=120000000000ULL){error=ETIMEDOUT;break;}
  error=tsleep_nsec(&sc->sc_dq153_busy,PWAIT,"fthd58on",100000000ULL);
  if(error && error!=EWOULDBLOCK)break;
 }
failed:
 r[3]=(uint32_t)error;fthd_active56_fail(sc,error);
 return error;
}

static int
fthd_open58_streamon(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat64_begin(sc,4,0,0);
 int error=fthd_open58_streamon_lat64_impl(sc);
 fthd_lat64_end(seq,error);return error;
}

static void
fthd_open58_close(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_open58_status;
 KERNEL_ASSERT_LOCKED();
 if(r[2]>r[21] && sc->sc_meta54_status[2]==3) {
  r[21]++;
  if(r[9]){r[29]=sc->sc_active56_engine->sc_stop107_completed;r[30]=sc->sc_repeat57_status[6];}
  else r[22]++;
  r[9]=0;
 }
}

static int
fthd_open58_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t r[64];struct facetimehd_softc *e=sc->sc_active56_engine;
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 memcpy(r,sc->sc_open58_status,sizeof(r));r[0]=0x4f503538U;r[1]=1;
 r[32]=sc->sc_active56_status[2];r[33]=sc->sc_dq153_generation;
 r[34]=sc->sc_pool145_count;r[35]=sc->sc_pool146_retired_count;r[36]=sc->sc_vm157_freed;
 if(e){r[37]=e->sc_session124;r[38]=e->sc_run110_state;r[39]=e->sc_worker133;r[61]=e->sc_pending131;}
 r[56]=sc->sc_meta54_status[6];r[57]=sc->sc_meta54_status[8];r[58]=sc->sc_dq153_completed;
 r[59]=sc->sc_queue112_produced;r[60]=sc->sc_video119_open;r[62]=sc->sc_repeat57_status[6];r[63]=sc->sc_repeat57_status[9];
 return sysctl_rdstruct(oldp,oldlenp,NULL,r,sizeof(r));
}
#endif /* FTHD_REOPEN58 */

/* IO59: serialize explicit STREAMOFF with camera PM. The FD and its pool
 * remain live until WAKEUP and a real new-engine publication. Chrome may then
 * perform the ordinary OFF -> REQBUFS0 -> REQBUFS -> ON sequence on that FD.
 */
#ifdef FTHD_IO59
#if !defined(FTHD_REOPEN58) || !defined(FTHD_ACTIVE57) || !defined(FTHD_VM157)
#error IO59 requires OPEN58, ACTIVE57 and the VM157 lease
#endif
static int
fthd_io59_streamoff_lat70_impl(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_io59_status,*q=sc->sc_active56_status;
 uint64_t begin,now;unsigned int generation;int error=0;
 KERNEL_ASSERT_LOCKED();r[0]=0x53543539U;r[1]=1;
 if(!sc->sc_run110_registered || !sc->sc_video119_open)return ENXIO;
 if(r[4] || cold)return EBUSY;
 if(r[13]==0xffffffffU)return EOVERFLOW;
 r[13]++;r[4]=1;generation=sc->sc_dq153_generation;
 if(fthd_active56_paused(sc)) {
  if(r[2]==0xffffffffU){error=EOVERFLOW;goto failed;}
  r[2]++;r[7]=sc->sc_repeat57_status[2];r[9]=generation;r[12]=q[2];
  begin=fthd_clock116();

  while(fthd_active56_paused(sc)) {
   now=fthd_clock116();r[6]=(uint32_t)((now-begin)/1000000ULL);
   if(!sc->sc_video119_open || sc->sc_meta54_status[2]!=3 ||
       sc->sc_dq153_generation!=generation || q[30]){error=ECANCELED;goto failed;}
   if(q[3] || sc->sc_repeat57_status[3]){error=q[3]?(int)q[3]:(int)sc->sc_repeat57_status[3];goto failed;}
   if(now-begin>=120000000000ULL){error=ETIMEDOUT;goto failed;}
   error=tsleep_nsec(&r[4],PWAIT,"fthd59off",100000000ULL);
   if(error && error!=EWOULDBLOCK)goto failed;
  }
  if(q[2]!=5 || q[3] || sc->sc_dq153_generation!=generation ||
      fthd_active56_front(sc)){error=q[3]?(int)q[3]:ECANCELED;goto failed;}
  r[6]=(uint32_t)((fthd_clock116()-begin)/1000000ULL);
  r[5]++;r[8]=sc->sc_repeat57_status[2];r[10]=sc->sc_dq153_generation;
 }
 error=fthd_active56_stop(sc);if(error)goto failed;
 if(q[2]!=6){error=EBUSY;goto failed;}
 fthd_video152_reset(sc);
 sc->sc_mmap54_status[8]=sc->sc_mmap54_status[10]=1;sc->sc_mmap54_status[9]=0;
 r[14]++;r[26]=sc->sc_dq153_generation;

 goto out;
failed:
 fthd_active56_fail(sc,error);
out:
 r[3]=(uint32_t)error;r[4]=0;wakeup(sc);return error;
}

/* LAT70 elapsed timing only; includes any original sleeps/nested work. */
static int
fthd_io59_streamoff(struct facetimehd_softc *sc)
{
 uint64_t seq=fthd_lat70_transition(sc,9);
 int error=fthd_io59_streamoff_lat70_impl(sc);
 if(seq)fthd_lat64_end(seq,error);
 return error;
}

/* REQBUFS0 ends this buffer ticket. It does not close/reopen the public FD or
 * free mapped pages. The original release has already retired those CPU pages.
 */
static void
fthd_io59_reqzero(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_io59_status;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_active56_status[2]!=6 || sc->sc_active56_status[3] ||
     sc->sc_repeat57_status[3] || !sc->sc_video119_open ||
     sc->sc_meta54_status[2]!=3 || sc->sc_pool145_count)return;
 fthd_open58_close(sc);
 r[15]++;r[23]=1;r[24]=sc->sc_meta54_status[3];r[25]=sc->sc_dq153_generation;
}

static int
fthd_io59_rearm(struct facetimehd_softc *sc)
{
 uint32_t *r=sc->sc_io59_status;int error,size=0;
 KERNEL_ASSERT_LOCKED();
 if(r[4] || !r[23] || !sc->sc_video119_open ||
     sc->sc_meta54_status[2]!=3 || r[24]!=sc->sc_meta54_status[3] ||
     sc->sc_pool145_count || sc->sc_pool145_busy ||
     sc->sc_open58_status[2]!=sc->sc_open58_status[21])return EBUSY;
 if(r[16]==0xffffffffU)return EOVERFLOW;
 r[16]++;r[19]=sc->sc_dq153_generation;r[21]=sc->sc_video119_open;
 /* The existing admission API takes a preparing metadata FD. This temporary
  * callback representation does not call MI close/open or alter FD ownership.
  * The preparing guard and original exclusive VM lease protect CPU-page reclaim.
  */
 sc->sc_meta54_status[2]=2;sc->sc_video119_open=0;
 error=fthd_open58_admit(sc,&size);
 sc->sc_video119_open=1;sc->sc_meta54_status[2]=3;
 r[18]=(uint32_t)error;r[20]=sc->sc_dq153_generation;
 if(!error){r[17]++;r[23]=0;}

 return error;
}

static void
fthd_io59_closed(struct facetimehd_softc *sc)
{
 KERNEL_ASSERT_LOCKED();sc->sc_io59_status[23]=0;sc->sc_io59_status[30]++;
}

static int
fthd_io59_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t r[64];struct facetimehd_softc *e=sc->sc_active56_engine;
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 memcpy(r,sc->sc_io59_status,sizeof(r));r[0]=0x53543539U;r[1]=1;
 r[32]=sc->sc_active56_status[2];r[33]=sc->sc_video119_open;r[34]=sc->sc_dq153_generation;
 r[35]=sc->sc_pool145_count;r[36]=sc->sc_open58_status[2];r[37]=sc->sc_open58_status[21];
 if(e){r[38]=e->sc_session124;r[39]=e->sc_worker133;r[40]=e->sc_pending131;r[41]=e->sc_run110_state;}
 r[42]=sc->sc_mmap151_mode;r[43]=sc->sc_stream152_stopping;r[44]=sc->sc_active56_status[7];
 r[45]=sc->sc_meta54_status[2];r[46]=sc->sc_repeat57_status[2];r[47]=sc->sc_repeat57_status[11];
 r[48]=sc->sc_meta54_status[3];r[49]=sc->sc_meta54_status[6];r[50]=sc->sc_meta54_status[8];
 return sysctl_rdstruct(oldp,oldlenp,NULL,r,sizeof(r));
}
#endif /* FTHD_IO59 */

#ifdef FTHD_SHORT63
/* SHORT63: live scalar ownership + VM157 status, no video open, no control
 * write, no VM claim/free, no device register access or retry. */
static int
fthd_short63_status(struct facetimehd_softc *sc,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 uint32_t r[64]={0},vm[8]={0};
 KERNEL_ASSERT_LOCKED();if(newp||newlen)return EPERM;
 if(!sc || !sc->sc_run110_registered)return ENXIO;
 r[0]=0x53543633U;r[1]=1;
 r[2]=sc->sc_session124;r[3]=sc->sc_run110_state;r[4]=sc->sc_run110_error;
 r[5]=sc->sc_worker133;r[6]=sc->sc_pending131;r[7]=sc->sc_video119_open;
 r[8]=sc->sc_meta54_status[2];r[9]=sc->sc_meta54_status[7];r[10]=sc->sc_run110_initial;
 r[11]=sc->sc_buf88_published[0];r[12]=sc->sc_buf88_published[1];
 r[13]=sc->sc_buf88_returned[0];r[14]=sc->sc_buf88_returned[1];
 r[15]=sc->sc_submit116[0];r[16]=sc->sc_submit116[1];
 r[17]=sc->sc_done116[0];r[18]=sc->sc_done116[1];r[19]=sc->sc_stop118_cutoff;
 r[20]=sc->sc_requeue108_returned;r[21]=sc->sc_queue112_produced;r[22]=sc->sc_stop107_completed;
 r[23]=sc->sc_stop118_requested;r[24]=sc->sc_stop118_observed;r[25]=sc->sc_stop118_drained;
 r[26]=sc->sc_irq102_disable_ok;r[27]=sc->sc_probe135_armed;r[28]=sc->sc_irq136_active;
 r[29]=sc->sc_pool145_count;r[30]=sc->sc_pool146_retired_count;r[31]=sc->sc_dq153_generation;
 if(sc->sc_video119_child)udv_video157_status(sc->sc_video119_child->dv_unit,vm);
 memcpy(&r[32],vm,sizeof(vm));r[40]=sc->sc_vm157_reclaims;r[41]=sc->sc_vm157_freed;
 r[42]=(uint32_t)sc->sc_vm157_bytes;r[43]=(uint32_t)(sc->sc_vm157_bytes>>32);
 r[44]=sc->sc_repeat54_status[34];r[45]=sc->sc_repeat54_status[35];r[46]=sc->sc_repeat54_status[36];
 r[47]=sc->sc_mmap54_status[50];r[48]=sc->sc_mmap54_status[51];r[49]=sc->sc_mmap54_status[52];
 r[50]=sc->sc_first54_status[11];r[51]=sc->sc_first54_status[12];
 r[52]=sc->sc_active56_status[2];r[53]=sc->sc_active56_status[3];
 r[54]=sc->sc_native54_status[5];r[55]=sc->sc_native54_status[4];
 /* 41..43 are restart receipts; 59 counts backing frees, 62 queue puts. */
 mtx_enter(&fthd_capture_lock);
 r[56]=0x494d5036U;r[57]=fthd_capture_live;r[58]=fthd_capture_orphans;
 r[59]=fthd_capture_frees;r[60]=fthd_capture_last_orphan;
 r[61]=fthd_capture_last_free;r[62]=fthd_capture_queue_drops;
 r[63]=sc->sc_stream152_started;
 mtx_leave(&fthd_capture_lock);
 return sysctl_rdstruct(oldp,oldlenp,NULL,r,sizeof(r));
}
#endif /* FTHD_SHORT63 */

static int
fthd_control110(int *name,u_int n,void *oldp,size_t *oldlenp,void *newp,size_t newlen)
{
 struct facetimehd_softc *sc=fthd_control110_sc;
 uint32_t status[8];int cmd,error;
 KERNEL_ASSERT_LOCKED();
 if(n==1 && name[0]==73)return fthd_lat71_mode(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==72)return fthd_early68_status(oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==71)return fthd_bulk66_mode(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==70)return fthd_bulk65_status(oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==69)return fthd_lat64_status(oldp,oldlenp,newp,newlen);
#ifdef FTHD_SHORT63
 if(n==1 && name[0]==68)return fthd_short63_status(sc,oldp,oldlenp,newp,newlen);
#endif
#ifdef FTHD_START61
 if(n==1 && name[0]==67)return fthd_start61_status(sc,oldp,oldlenp,newp,newlen);
#endif
#ifdef FTHD_REOPEN58
 if(n==1 && name[0]==65)return fthd_open58_status(sc,oldp,oldlenp,newp,newlen);
#endif
#ifdef FTHD_IO59
 if(n==1 && name[0]==66)return fthd_io59_status(sc,oldp,oldlenp,newp,newlen);
#endif

#ifdef FTHD_ACTIVE57
 if(n==1 && name[0]==64)return fthd_repeat57_status(sc,oldp,oldlenp,newp,newlen);
#endif

#ifdef FTHD_ACTIVE56
 if(n==1 && name[0]==63)return fthd_active56_status(sc,oldp,oldlenp,newp,newlen);
 if(newp && newlen && sc->sc_active56_status[2])return EBUSY;
#endif

 if(!sc || !sc->sc_run110_registered) return ENXIO;
 if(n==1 && name[0]==62)return fthd_auto55_status(sc,oldp,oldlenp,newp,newlen);
 if(newp && newlen && sc->sc_auto55_status[2])return EBUSY;
 if(n==1 && name[0]==61)return fthd_cpu54_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==59)return fthd_repeat54_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==60)return fthd_meta54_status(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==58)return fthd_pm54_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==57)return fthd_first54_status(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==56)return fthd_reclaim54_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==55)return fthd_mmap54_status(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==54)return fthd_recover54_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==53)return fthd_reopen54_status(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==52)return fthd_native54_status(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==51)return fthd_cam54_control(sc,oldp,oldlenp,newp,newlen);
 if(newp && sc->sc_native54_status[2])return EBUSY;
 if(n==1 && name[0]==48)return fthd_cam34_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]>=49 && name[0]<=50)return fthd_cam34_export(sc,(unsigned int)(name[0]-49),oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==47)return fthd_cam33_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==46)return fthd_cam32_control(sc,oldp,oldlenp,newp,newlen);
 if(newp && sc->sc_cam32_status[3])return EBUSY;
 if(n==1 && name[0]==45)return fthd_cam31_control(sc,oldp,oldlenp,newp,newlen);
 if(newp && sc->sc_cam31_status[2] && (sc->sc_cam31_status[4] || sc->sc_cam31_status[13]))return EBUSY;
 if(n==1 && name[0]==44)return fthd_cam30_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam30_active || (sc->sc_cam30_attempted && !sc->sc_cam30_done)) {
  if(n==1 && name[0]==43 && !newp && !newlen)return fthd_cam29_control(sc,oldp,oldlenp,newp,newlen);
  return EBUSY;
 }
 if(n==1 && name[0]==43)return fthd_cam29_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam29_active || !sc->sc_cam30_done)return EBUSY;
 if(n==1 && name[0]==42)return fthd_cam28_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==41)return fthd_cam27_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==40)return fthd_cam26_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==39)return fthd_cam25_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==38)return fthd_cam24_status(sc,-1,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]>=0x4800 && name[0]<0x4880)
  return fthd_cam24_status(sc,name[0]-0x4800,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==37)return fthd_cam23_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==35)return fthd_cam20_control(sc,oldp,oldlenp,newp,newlen);
 if(newp && (!sc->sc_cam20_selected || !sc->sc_cam20_mode))return EINVAL;
 if(n==1 && name[0]==34)return fthd_cam19_status(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==33)return fthd_cam18_seed_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==32)return fthd_cam17_frames_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam17_active || (sc->sc_cam17_attempted && newp) ||
     (sc->sc_cam17_clear_attempted && !sc->sc_cam17_clear_done && newp))return EBUSY;
 if(n==1 && name[0]==31)return fthd_cam16_records_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam16_active || (sc->sc_cam16_attempted && newp))return EBUSY;
 if(n==1 && name[0]==30)return fthd_cam15_shm_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam15_active || (sc->sc_cam15_attempted && newp))return EBUSY;
 if(n==1 && name[0]==29)return fthd_cam14_channels_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam14_active || (sc->sc_cam14_attempted && newp))return EBUSY;
 if(n==1 && name[0]==28)return fthd_cam13_reply_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam13_active || (sc->sc_cam13_reply_attempted && newp))return EBUSY;
 if(n==1 && name[0]==27)return fthd_cam12_args_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam12_active || (sc->sc_cam12_attempted && newp))return EBUSY;
 if(n==1 && name[0]==26)return fthd_cam11_params_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam11_active || (sc->sc_cam11_attempted && newp))return EBUSY;
 if(n==1 && name[0]==25)return fthd_cam10_isp_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam10_active || sc->sc_cam10_start_attempted ||
     (sc->sc_cam10_prep_complete && sc->sc_cam10_prep_error))return EBUSY;
 if(n==1 && name[0]==24)return fthd_cam9_power_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam9_active || (sc->sc_cam9_attempted && newp))return EBUSY;
 if(n==1 && name[0]==23)return fthd_cam8_fw_control(sc,oldp,oldlenp,newp,newlen);
 if(sc->sc_cam8_fw_active && newp)return EBUSY;
 if(n==1 && name[0]==22)return fthd_cam7_mem_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==21)return fthd_cam6_ddr_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && name[0]==20)return fthd_cam5_link_control(sc,oldp,oldlenp,newp,newlen);
 if(n==1 && (name[0]==18 || name[0]==19))return fthd_cam4_snapshot(sc,name[0],oldp,oldlenp,newp,newlen);
#ifdef FTHD_VM156
 if(n==1&&name[0]==13)return fthd_vm156(oldp,oldlenp,newp,newlen);
#endif
#ifdef FTHD_VM158
 if(n==1&&name[0]==15)return fthd_status158(sc,oldp,oldlenp,newp,newlen);
#endif
#ifdef FTHD_VM157
 if(n==1&&name[0]==14)return fthd_status157(sc,oldp,oldlenp,newp,newlen);
#endif
#ifdef FTHD_ACPI184
 if(n==1&&name[0]==17)return fthd_acpi184_read(oldp,oldlenp,newp,newlen);
#endif
 if(n==1&&name[0]==16)return fthd_trace176(sc,oldp,oldlenp,newp,newlen);
 if(n!=1 || name[0]<0 || name[0]>12) return EINVAL;
 if(name[0]==12){
  if(newp||newlen)return EPERM;
  status[0]=1;status[1]=sc->sc_dq153_generation;status[2]=sc->sc_dq153_busy;
  status[3]=sc->sc_dq153_waits;status[4]=sc->sc_dq153_signals;
  status[5]=sc->sc_dq153_cancels;status[6]=sc->sc_dq153_completed;status[7]=sc->sc_dq153_eagain;
  return sysctl_rdstruct(oldp,oldlenp,NULL,status,sizeof(status));
 }
 if(name[0]==11)return fthd_mmap151(sc,oldp,oldlenp,newp,newlen);
 if(name[0]==10)return fthd_synthetic149(sc,oldp,oldlenp,newp,newlen);
 if(name[0]==9) return fthd_stop118(sc,oldp,oldlenp,newp,newlen);
 if(name[0]==8) return fthd_trace114(sc,oldp,oldlenp,newp,newlen);
 if(name[0]==7) return fthd_timing113(sc,oldp,oldlenp,newp,newlen);
 if(name[0]>=4) return fthd_queue112(sc,name[0],oldp,oldlenp,newp,newlen);
 if(name[0]>=2) {
  struct fthd_live111 *snap;
  if(newp || newlen) return EPERM;
  if(!sc->sc_live111 || !sc->sc_live111->hdr[1]) return EAGAIN;
  if(name[0]==3) {
   memcpy(status,sc->sc_live111->hdr,sizeof(status));
   return sysctl_rdstruct(oldp,oldlenp,NULL,status,sizeof(status));
  }
  if(!oldp) {*oldlenp=sizeof(*snap);return 0;}
  if(*oldlenp<sizeof(*snap)) {*oldlenp=sizeof(*snap);return ENOMEM;}
  snap=malloc(sizeof(*snap),M_DEVBUF,M_NOWAIT);
  if(!snap) return ENOMEM;
  /* copyout may sleep: keep a private, immutable per-read snapshot. */
  memcpy(snap,sc->sc_live111,sizeof(*snap));
  error=sysctl_rdstruct(oldp,oldlenp,NULL,snap,sizeof(*snap));
  free(snap,M_DEVBUF,sizeof(*snap));
  return error;
 }
 if(name[0]==0) {
  if(newp || newlen) return EPERM;
  status[0]=1;status[1]=sc->sc_run110_state;status[2]=(sc->sc_run110_state==4 || sc->sc_run110_state==5)?sc->sc_run110_error:0;
  status[3]=sc->sc_run110_initial?2+sc->sc_requeue108_returned:0;
  status[4]=sc->sc_stop107_completed;status[5]=sc->sc_irq102_disable_ok;
  status[6]=fthd_export105_hook!=NULL;status[7]=sc->sc_series109_round;
  return sysctl_rdstruct(oldp,oldlenp,NULL,status,sizeof(status));
 }
 if(!newp || newlen!=sizeof(cmd) || oldp || *oldlenp) return EINVAL;
 if((error=copyin(newp,&cmd,sizeof(cmd)))!=0) return error;
 /* copyin can sleep; recheck state afterwards under the kernel lock. */
 if(cmd!=1) return EINVAL;
 if(sc->sc_run110_state!=1 || sc->sc_video119_open || sc->sc_video120_active) return EBUSY;
 return fthd_queue132(sc,1,0);
}
static void
fthd_worker132(void *arg)
{
 struct facetimehd_softc *sc=arg;
 unsigned int requested=sc->sc_pending131;
 int error=EIO,entered=0;
 KERNEL_ASSERT_LOCKED();
 if(sc->sc_worker133 || sc->sc_run110_state!=2 || requested<1 || requested>FTHD131_SESSIONS)goto out;
 if(sc->sc_ih134) {
  mtx_enter(&sc->sc_probe135_mtx);
  if(sc->sc_probe135_armed || sc->sc_irq136_active){mtx_leave(&sc->sc_probe135_mtx);goto out;}
  sc->sc_probe135_tried=sc->sc_probe135_closed=sc->sc_probe135_delivered=0;
  sc->sc_probe135_timeout=sc->sc_probe135_early=sc->sc_probe135_bad=0;
  sc->sc_probe135_start=sc->sc_probe135_elapsed=0;sc->sc_probe135_error=0;
  sc->sc_probe135_pending=sc->sc_probe135_cmd=sc->sc_probe135_tail_pending=sc->sc_probe135_tail_cmd=0;
  sc->sc_irq136_seq=sc->sc_irq136_windows=sc->sc_irq136_irqs=sc->sc_irq136_ready=sc->sc_irq136_seen=0;
  sc->sc_irq136_timeouts=sc->sc_irq136_sleeps=sc->sc_irq136_early=sc->sc_irq136_preirq=0;
  sc->sc_irq136_error=0;
  mtx_leave(&sc->sc_probe135_mtx);
 }
 sc->sc_worker133=1;entered=1;sc->sc_pause133_site=sc->sc_wakes133=0;
 memset(sc->sc_pauses133,0,sizeof(sc->sc_pauses133));
 sc->sc_waits133a=sc->sc_immediate133a=sc->sc_fast133a=sc->sc_slow133a=sc->sc_polls133a=0;
 memset(&sc->sc_ack138,0,sizeof(sc->sc_ack138));
 memset(&sc->sc_ack139,0,sizeof(sc->sc_ack139));
 sc->sc_windows133b=sc->sc_hits133b=sc->sc_polls133b=sc->sc_sleeps133b=0;
 if(requested==1) {
  if(sc->sc_session124 || !sc->sc_fw_pending)goto out;
  if(sc->sc_video120_active && (sc->sc_cancel124 || !sc->sc_video119_open)) {
   error=ECANCELED;goto out;
  }
  error=fthd_first132(sc);
  if (sc->sc_dma355_prepared != NULL) {
   fthd_dma85_release(sc, sc->sc_dma355_prepared);
   sc->sc_dma355_prepared = NULL;
  }
 } else {
  if(!sc->sc_video120_active || requested!=sc->sc_session124+1)goto out;
  error=fthd_restart132(sc);
 }
out:
 if(entered) {
  sc->sc_worker133=0;sc->sc_pause133_site=0;

  if (sc->sc_ih134)
   (void)fthd_irq102_fenced(sc, NULL);
 }
 if(!error&&sc->sc_mmap151_error)error=sc->sc_mmap151_error;
 sc->sc_run110_error=error;sc->sc_run110_state=error?5:4;
#ifdef FTHD_ACTIVE56
 fthd_active56_complete(sc,error);
#endif

 if (sc->sc_first54_snap == FTHD_SNAP_FAILED)
  wakeup(&sc->sc_dq153_busy);
 else
  fthd_notify121(sc);
 wakeup(sc);
#ifdef FTHD_ACTIVE57
 fthd_repeat57_finished(sc);
#endif

 kthread_exit(0);
}
