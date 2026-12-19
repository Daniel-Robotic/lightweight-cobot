#!/bin/bash

# Немедленно останавливаем скрипт, если какая-либо команда завершилась с ошибкой.
set -e

# Отключаем пользовательские и проектные конфиги uv, чтобы среда была чистой.
export UV_NO_CONFIG=1

# Коды цветов терминала для более наглядного вывода.
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[0;33m'
CYAN='\033[0;36m'
NC='\033[0m'
BOLD='\033[1m'

# Версия Python, необходимая для работы cobot CLI (целевая среда Ubuntu 24.04 / ROS 2 Jazzy).
PYTHON_VERSION="3.12"
REPO_URL="https://gitverse.ru/daniel-robotics/lightweight-cobot.git"

# Ветка для клонирования. Можно переопределить: curl ... | bash -s dev.
# По умолчанию используется master.
REPO_BRANCH="${REPO_BRANCH:-${1:-master}}"

# Каталог клонирования проекта. Переопределяется переменной COBOT_INSTALL_DIR.
INSTALL_DIR="${COBOT_INSTALL_DIR:-$HOME/.lwc}"

# Определяем интерактивный режим: при запуске через curl | bash stdin не является терминалом.
if [ -t 0 ]; then IS_INTERACTIVE=true; else IS_INTERACTIVE=false; fi

# Вспомогательные функции журналирования: одна строка на уровень важности.
log_info()    { echo -e "${CYAN}[*]${NC} $1"; }
log_success() { echo -e "${GREEN}[ok]${NC} $1"; }
log_warn()    { echo -e "${YELLOW}[!]${NC} $1"; }
log_error()   { echo -e "${RED}[err]${NC} $1"; exit 1; }

# Запускает команду тихо и показывает её вывод только при ошибке.
# Так обычная установка выглядит аккуратно, а детали ошибки всё равно видны.
run_quiet() {
    local _log
    _log="$(mktemp /tmp/lwc-cmd.XXXXXX.log)"
    if "$@" </dev/null >"$_log" 2>&1; then
        rm -f "$_log"
    else
        cat "$_log" >&2
        rm -f "$_log"
        return 1
    fi
}

print_banner() {
    echo ""
    echo -e "${BOLD}"
    echo "┌─────────────────────────────────────────────────────────┐"
    echo "│               Установщик Lightweight Cobot              │"
    echo "└─────────────────────────────────────────────────────────┘"
    echo -e "${NC}"
}

# Определяем текущую ОС и пакетный менеджер для установки зависимостей.
detect_os() {
    case "$(uname -s)" in
        Linux*)
            OS="linux"
            # Выбираем первый доступный пакетный менеджер.
            if command -v apt-get &>/dev/null; then PKG_MANAGER="apt"
            elif command -v dnf &>/dev/null; then PKG_MANAGER="dnf"
            elif command -v pacman &>/dev/null; then PKG_MANAGER="pacman"
            else PKG_MANAGER="unknown"
            fi
            ;;
        Darwin*) OS="macos" ;;
        *) log_error "Неподдерживаемая ОС: $(uname -s)" ;;
    esac
    log_info "ОС: $OS"
}

# Устанавливает системные пакеты через обнаруженный пакетный менеджер.
pkg_install() {
    case "$PKG_MANAGER" in
        apt)    run_quiet sudo apt-get update -qq && run_quiet sudo apt-get install -y --no-install-recommends "$@" ;;
        dnf)    run_quiet sudo dnf install -y "$@" ;;
        pacman) run_quiet sudo pacman -S --noconfirm "$@" ;;
        *)      log_error "Не удалось установить $* — неизвестный пакетный менеджер" ;;
    esac
}

# Проверяет наличие git и устанавливает его при отсутствии.
check_git() {
    log_info "Проверка git..."
    if command -v git &>/dev/null; then
        log_success "git $(git --version | awk '{print $3}') найден"
        return
    fi
    log_info "Установка git..."
    case "$OS" in
        linux) pkg_install git ;;
        macos) run_quiet xcode-select --install 2>/dev/null || run_quiet brew install git ;;
    esac
    command -v git &>/dev/null || log_error "Не удалось установить git"
    log_success "git $(git --version | awk '{print $3}') установлен"
}

# Проверяет наличие Docker и устанавливает его при отсутствии.
check_docker() {
    log_info "Проверка Docker..."
    if command -v docker &>/dev/null; then
        log_success "Docker $(docker --version | awk '{print $3}' | tr -d ',') найден"
        return
    fi
    log_info "Установка Docker..."
    # Скачиваем установщик во временный файл, а не запускаем через pipe,
    # чтобы ошибки сети и установщика были видны по отдельности.
    local _installer
    _installer="$(mktemp /tmp/lwc-docker.XXXXXX.sh)"
    if ! curl -fsSL https://get.docker.com -o "$_installer"; then
        rm -f "$_installer"
        log_error "Не удалось скачать установщик Docker"
    fi
    run_quiet sh "$_installer" || { rm -f "$_installer"; log_error "Установка Docker не удалась"; }
    rm -f "$_installer"
    command -v docker &>/dev/null || log_error "Docker не найден после установки"
    log_success "Docker $(docker --version | awk '{print $3}' | tr -d ',') установлен"
    # Добавляем текущего пользователя в группу docker, чтобы не требовался sudo.
    if [ "$(id -u)" -ne 0 ] && command -v usermod &>/dev/null; then
        sudo usermod -aG docker "$USER"
        log_warn "Пользователь $USER добавлен в группу docker — перезайдите в систему"
    fi
}

# Устанавливает менеджер пакетов uv для изолированных Python-окружений.
install_uv() {
    log_info "Проверка uv..."
    # uv может находиться в ~/.local/bin или ~/.cargo/bin.
    UV_CMD=""
    for candidate in "uv" "$HOME/.local/bin/uv" "$HOME/.cargo/bin/uv"; do
        if command -v "$candidate" &>/dev/null 2>&1; then
            UV_CMD="$candidate"
            break
        fi
    done
    if [ -n "$UV_CMD" ]; then
        log_success "uv $($UV_CMD --version | awk '{print $2}') найден"
        return
    fi
    log_info "Установка uv..."
    # Два отдельных временных файла — для установщика и его журнала,
    # чтобы различать ошибку скачивания и ошибку установки.
    local _log _installer
    _log="$(mktemp /tmp/lwc-uv.XXXXXX.log)"
    _installer="$(mktemp /tmp/lwc-uv-installer.XXXXXX.sh)"
    if ! curl -LsSf https://astral.sh/uv/install.sh -o "$_installer" 2>"$_log"; then
        cat "$_log" >&2; rm -f "$_log" "$_installer"
        log_error "Не удалось скачать установщик uv"
    fi
    if sh "$_installer" >> "$_log" 2>&1; then
        rm -f "$_installer"
        for candidate in "$HOME/.local/bin/uv" "$HOME/.cargo/bin/uv"; do
            [ -x "$candidate" ] && UV_CMD="$candidate" && break
        done
        if [ -z "$UV_CMD" ]; then
            cat "$_log" >&2; rm -f "$_log"
            log_error "uv установлен, но исполняемый файл не найден"
        fi
        rm -f "$_log"
        log_success "uv $($UV_CMD --version | awk '{print $2}') установлен"
    else
        cat "$_log" >&2; rm -f "$_log" "$_installer"
        log_error "Не удалось установить uv"
    fi
}

# Проверяет наличие нужной версии Python через uv и устанавливает её при отсутствии.
check_python() {
    log_info "Проверка Python $PYTHON_VERSION..."
    local py_path
    py_path="$("$UV_CMD" python find "$PYTHON_VERSION" </dev/null 2>/dev/null)" || true
    if [ -n "$py_path" ]; then
        local ver
        ver="$("$py_path" --version 2>&1)" || true
        log_success "${ver:-Python $PYTHON_VERSION} найден"
        return
    fi
    log_info "Установка Python $PYTHON_VERSION через uv..."
    run_quiet "$UV_CMD" python install "$PYTHON_VERSION" || log_error "Не удалось установить Python $PYTHON_VERSION"
    log_success "Python $PYTHON_VERSION установлен"
}

# Определяет расположение проекта: уже внутри репозитория, ранее склонирован
# или требуется первичное клонирование.
resolve_install_dir() {
    local script_dir
    script_dir="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null && pwd || pwd)"
    local repo_branch="$REPO_BRANCH"

    # Запуск из уже склонированного репозитория (не через curl|bash).
    if [ -f "$script_dir/setup.py" ] && [ -d "$script_dir/.git" ]; then
        INSTALL_DIR="$script_dir"
        log_info "Используется существующий репозиторий: $INSTALL_DIR"
        return
    fi

    # Репозиторий уже склонирован — обновляем вместо повторного клонирования.
    if [ -d "$INSTALL_DIR/.git" ]; then
        log_info "Репозиторий уже есть в $INSTALL_DIR — получение обновлений..."
        git -C "$INSTALL_DIR" pull --ff-only origin "$repo_branch" </dev/null \
            && log_success "Репозиторий обновлён" \
            || log_warn "Не удалось получить обновления — используется текущая версия"
        return
    fi

    # Каталог есть, но это не git-репозиторий (частичная установка) — удаляем.
    if [ -d "$INSTALL_DIR" ]; then
        log_warn "Удаление неполного каталога $INSTALL_DIR..."
        rm -rf "$INSTALL_DIR"
    fi

    log_info "Клонирование репозитория в $INSTALL_DIR..."
    mkdir -p "$(dirname "$INSTALL_DIR")"
    # Повторяем до 5 попыток из-за нестабильности git-сервера на медленных соединениях.
    local attempt=1
    while [ $attempt -le 5 ]; do
        if git clone --depth 1 --branch "$repo_branch" "$REPO_URL" "$INSTALL_DIR" </dev/null; then
            log_success "Репозиторий склонирован в $INSTALL_DIR"
            return
        fi
        log_warn "Клонирование не удалось (попытка $attempt/5), повтор..."
        rm -rf "$INSTALL_DIR"
        attempt=$((attempt + 1))
    done
    log_error "Не удалось склонировать репозиторий после 5 попыток"
}

# Устанавливает cobot CLI как редактируемый инструмент uv, чтобы изменения
# в исходниках применялись сразу.
install_cobot() {
    log_info "Установка cobot CLI..."
    cd "$INSTALL_DIR"
    # uv tool install создаёт изолированное окружение и кладёт бинарник в ~/.local/bin.
    run_quiet "$UV_CMD" tool install --python "$PYTHON_VERSION" --editable . \
        || log_error "Не удалось установить cobot"
    log_success "cobot установлен"
}

# Добавляет ~/.local/bin в PATH в конфиг оболочки, если его там ещё нет.
setup_path() {
    local bin_dir="$HOME/.local/bin"
    local shell_rc
    case "$SHELL" in
        */zsh)  shell_rc="$HOME/.zshrc" ;;
        */fish) shell_rc="$HOME/.config/fish/config.fish" ;;
        *)      shell_rc="$HOME/.bashrc" ;;
    esac
    # Экспортируем PATH и в текущую сессию, чтобы cobot setup работал без перезахода.
    if [[ ":$PATH:" != *":$bin_dir:"* ]]; then
        echo "" >> "$shell_rc"
        echo "export PATH=\"$bin_dir:\$PATH\"" >> "$shell_rc"
        export PATH="$bin_dir:$PATH"
    fi
    command -v cobot &>/dev/null && log_success "cobot -> $(command -v cobot)"
}

print_success() {
    echo ""
    echo -e "${GREEN}${BOLD}Установка завершена!${NC}"
    echo ""
    echo "  Следующие шаги:"
    echo ""
    echo -e "  ${CYAN}cobot setup${NC}         — установить ROS 2 Jazzy, Gazebo Harmonic и сцену, собрать проект"
    echo -e "  ${CYAN}cobot --help${NC}        — показать все доступные команды"
    echo ""
}

# Запускает интерактивный мастер настройки сразу после установки.
run_setup() {
    # Явная проверка, потому что PATH может ещё не включать ~/.local/bin в этой сессии.
    if ! command -v cobot &>/dev/null; then
        log_warn "cobot не найден в PATH, пробуем полный путь..."
        local cobot_bin="$HOME/.local/bin/cobot"
        if [ -x "$cobot_bin" ]; then
            export PATH="$HOME/.local/bin:$PATH"
        else
            log_error "Бинарник cobot не найден — выполните: source ~/.bashrc && cobot setup"
        fi
    fi

    log_info "Запуск cobot setup..."

    # При запуске через curl | bash дочерний процесс не может обновить окружение
    # родительского терминала.
    if [ "$IS_INTERACTIVE" = false ]; then
        echo ""
        echo "  Чтобы применить изменения PATH в этом терминале, выполните:"
        echo "    source ~/.bashrc   (bash)"
        echo "    source ~/.zshrc    (zsh)"
        echo ""
    fi
}

main() {
    print_banner

    # Заранее запрашиваем пароль sudo, чтобы последующие вызовы sudo работали молча.
    # Пропускаем, если уже запущены от root.
    if [ "$(id -u)" -ne 0 ]; then
        log_info "Некоторым шагам нужны права администратора. Введите пароль:"
        sudo -v || log_error "Не удалось пройти аутентификацию sudo"
    fi

    detect_os
    check_git
    check_docker
    install_uv
    check_python
    resolve_install_dir
    install_cobot
    setup_path
    print_success
    run_setup
}

main
