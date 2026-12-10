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

### 1. Извлечение прошивки

Прошивка извлекается из официального обновления Apple с помощью скрипта из проекта `patjak/facetimehd-firmware`.

```sh
# Клонируйте репозиторий с инструментом извлечения
git clone https://github.com/patjak/facetimehd-firmware.git
cd facetimehd-firmware

# Запустите извлечение (потребуется curl, xz, cpio)
make
doas make install
```

Скрипт скачает образ обновления Apple, извлечёт `facetimehd`-прошивку и установит её в `/usr/lib/firmware/facetimehd/` (или в `/lib/firmware/facetimehd/`).

> Если в вашей системе нет `git`, скачайте zip-архив с GitHub и распакуйте вручную.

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

## 🔧 Устранение неполадок

- **`modload: file not found`** — убедитесь, что модуль собран и путь к нему указан верно.
- **`dmesg` показывает ошибку прошивки** — проверьте, что файлы прошивки лежат в `/usr/lib/firmware/facetimehd/` и имеют правильные права доступа.
- **Камера не появляется** — проверьте `dmesg` на предмет сообщений о PCIe-устройстве `14e4:1570`. Возможно, требуется дополнительная настройка ACPI или отключение конфликтующих устройств.

## 📜 Лицензия

Код драйвера распространяется под лицензией **ISC** (текст см. в файле `LICENSE`).

Прошивка Apple является проприетарной и не входит в этот репозиторий.

## 🙏 Благодарности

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
git clone https://github.com/<ВАШ_АККАУНТ>/facetimehd-openbsd.git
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


