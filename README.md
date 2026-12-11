Драйвер камеры **FaceTime HD** (Broadcom `14e4:1570`) для **OpenBSD 8.0-stable amd64**.

Драйвер написан по мотивам проекта [patjak/facetimehd](https://github.com/patjak/facetimehd) (использована последовательность инициализации оборудования) и адаптирован для ядра OpenBSD.

## Статус

- Целевая платформа: **OpenBSD 8.0-stable amd64**
- Целевое оборудование: **MacBookPro11,5** A1398 (Broadcom `14e4:1570`)
- Драйвер использует проприетарную прошивку Apple, которая **не распространяется** в этом репозитории.
- На другом оборудовании (MacBook) работа драйвера не проверялась, но вполне возможна.  

## Требования

- Установленная OpenBSD 8.0-stable (amd64) с исходниками ядра.
- Компилятор и утилиты сборки (`base` + `comp` наборы).
- Утилиты для извлечения прошивки: `curl`, `xz`, `cpio`, `gzip` (доступны в базовой системе или через пакеты).
- Права `root` для загрузки модуля ядра.

## Установка

## 1. Создание рабочего каталога

```sh
mkdir -p MyFirmware
cd MyFirmware
```

## 2. Установка необходимых утилит

```sh
doas pkg_add curl xz gcpio
```

`curl` — для скачивания диапазона байт из DMG.
`xz` — даёт `xzcat` для распаковки xz-потока.
`gcpio` — GNU cpio (в OpenBSD ставится с префиксом `g`), понимает `--format odc` и умеет извлекать файл из неполного cpio-архива`.

## 3. Загрузка диапазона из DMG и извлечение драйвера

```sh
curl -k -s -S -L -f --retry 3 --retry-delay 2 --http1.1 -N \
  -r 204909802-207733123 \
  'https://updates.cdn-apple.com/2019/cert/041-88431-20191011-e7ee7d98-2878-4cd9-bc0a-d98b3a1e24b1/OSXUpd10.11.5.dmg' \
  | xzcat -q 2>/dev/null \
  | gcpio --format odc -i -d './System/Library/Extensions/AppleCameraInterface.kext/Contents/MacOS/AppleCameraInterface'
```

Сообщение `xzcat: Unexpected end of input` подавлено через `2>/dev/null` — это ожидаемо, потому что диапазон байт обрезает xz-поток в конце, но `gcpio` успевает извлечь файл.

## 4. Проверка, что драйвер извлечён

```sh
ls -l System/Library/Extensions/AppleCameraInterface.kext/Contents/MacOS/AppleCameraInterface
```

Файл должен существовать и иметь размер около 800 КБ.

## 5. Перенос драйвера в текущий каталог

```sh
mv System/Library/Extensions/AppleCameraInterface.kext/Contents/MacOS/AppleCameraInterface .
rm -rf System
```

## 6. Проверка хеша драйвера

```sh
sha256 -r AppleCameraInterface
```

Ожидается:

```
f56e68a880b65767335071531a1c75f3cfd4958adc6d871adf8dbf3b788e8ee1 AppleCameraInterface
```

## 7. Извлечение прошивки из драйвера

Смещение прошивки внутри драйвера — `81920`, размер — `603715` байт, внутри gzip.

```sh
dd if=AppleCameraInterface of=firmware.bin.tmp bs=1 skip=81920 count=603715
zcat firmware.bin.tmp > firmware.bin
rm -f firmware.bin.tmp
```

## 8. Проверка хеша прошивки

```sh
sha256 -r firmware.bin
```

Ожидается:

```
e3e6034a67dfdaa27672dd547698bbc5b33f47f1fc7f5572a2fb68ea09d32d3d firmware.bin
```

## 9. Установка прошивки в `/etc/firmware/facetimehd/`

```sh
doas mkdir -p /etc/firmware/facetimehd
doas install -m 644 firmware.bin /etc/firmware/facetimehd/firmware.bin
```

## 10. Проверка результата

```sh
ls -l /etc/firmware/facetimehd/firmware.bin
```

Готово: прошивка 1.43.0 лежит по пути `/etc/firmware/facetimehd/firmware.bin`.


### 2. Сборка драйвера

```sh
# Клонируйте этот репозиторий
git clone https://github.com/<ВАШ_АККАУНТ>/facetimehd-openbsd.git
cd facetimehd-openbsd

# Соберите модуль ядра
make
```

Если сборка прошла успешно, в текущем каталоге появится файл модуля (например, `facetimehd.o` или `facetimehd.kmod` — в зависимости от структуры вашего Makefile).

### 3. Загрузка модуля

```sh
# Загрузите модуль в ядро
doas modload ./facetimehd.o   # или ./facetimehd.kmod

# Проверьте, что модуль загружен
modstat | grep facetimehd

# Посмотрите системный лог на предмет ошибок
dmesg | tail -20
```

Если драйвер загрузился корректно, камера должна определиться как устройство видео.

### 4. Автозагрузка (опционально)

Чтобы модуль загружался автоматически при старте системы, добавьте его в `/etc/rc.conf.local` или используйте `modload` в локальном скрипте автозагрузки. Точный способ зависит от вашей конфигурации.

## Устранение неполадок

- **`modload: file not found`** — убедитесь, что модуль собран и путь к нему указан верно.
- **`dmesg` показывает ошибку прошивки** — проверьте, что файлы прошивки лежат в `/usr/lib/firmware/facetimehd/` и имеют правильные права доступа.
- **Камера не появляется** — проверьте `dmesg` на предмет сообщений о PCIe-устройстве `14e4:1570`. Возможно, требуется дополнительная настройка ACPI или отключение конфликтующих устройств.

## Лицензия

Код драйвера распространяется под лицензией **ISC** (текст см. в файле `LICENSE`).

Прошивка Apple является проприетарной и не входит в этот репозиторий.

## Благодарности

- [Patrik Jakobsson](https://github.com/patjak) и участники проекта `facetimehd` за reverse-engineering и документацию.
```

## 🛠 Пошаговая инструкция (аналог «Get Started» у patjak)

Ниже — последовательность шагов, аналогичная той, что приведена на странице [Get Started](https://github.com/patjak/facetimehd/wiki/Get-Started), но с учётом особенностей OpenBSD.

### Шаг 1. Извлечение прошивки

```sh
git clone https://github.com/patjak/facetimehd-firmware.git
cd facetimehd-firmware
make
doas make install
```

Убедитесь, что файлы появились в `/usr/lib/firmware/facetimehd/`:

```sh
ls -l /usr/lib/firmware/facetimehd/
```

### Шаг 2. Сборка драйвера

```sh
git clone https://github.com/foxlib/facetimehd-openbsd.git
cd facetimehd-openbsd
make
```

### Шаг 3. Загрузка модуля

```sh
doas modload ./facetimehd.o   # или ./facetimehd.kmod
modstat | grep facetimehd
dmesg | tail -20
```

### Шаг 4. Проверка

Устройство видео должно появиться в `/dev/`. Проверьте:

```sh
ls /dev/video*
```

Если камера поддерживается, можно протестировать захват видео через `ffmpeg` или `mpv`.

---

## 💡 Примечания для OpenBSD


