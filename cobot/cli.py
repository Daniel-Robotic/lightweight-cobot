"""Единая точка входа терминального управления проектом cobot."""

import argparse

# Импортируем модули команд, чтобы зарегистрировать их подпарсеры.
from cobot.commands import clean as cmd_clean
from cobot.commands import delete as cmd_delete
from cobot.commands import docker_setup as cmd_docker_setup
from cobot.commands import doc_setup as cmd_doc_setup
from cobot.commands import doctor as cmd_doctor
from cobot.commands import local_setup as cmd_local_setup
from cobot.commands import logs as cmd_logs
from cobot.commands import rebuild as cmd_rebuild
from cobot.commands import restart as cmd_restart
from cobot.commands import robot_setup as cmd_robot_setup
from cobot.commands import run as cmd_run
from cobot.commands import setup as cmd_setup
from cobot.commands import status as cmd_status
from cobot.commands import stop as cmd_stop
from cobot.commands import test as cmd_test
from cobot.commands import update as cmd_update
from cobot.commands import version as cmd_version

# Группы команд, отображаемые в --help.
# Добавляйте новые команды в подходящую группу при расширении CLI.
_GROUPS = [
    ("Настройка", [
        ("setup",        "первичная настройка: документация, сборка, робот"),
        ("local-setup",  "установить ROS 2 Jazzy и собрать проект через colcon"),
        ("docker-setup", "собрать или скачать Docker-образы KUKA iiwa7"),
        ("doc-setup",    "запустить или остановить сервер документации"),
        ("robot-setup",  "настроить cobot-setting.yaml интерактивно"),
    ]),
    ("Запуск и управление", [
        ("run",     "запустить симуляцию Gazebo или реального робота (local/docker)"),
        ("gazebo",  "открыть Gazebo GUI для текущей симуляции"),
        ("rviz",    "открыть RViz для текущего экземпляра"),
        ("stop",    "остановить экземпляр с подтверждением останова движения"),
        ("restart", "перезапустить экземпляр проекта"),
        ("status",  "показать состояние, порты и окна экземпляра"),
        ("doctor",  "проверить настройки, компоненты и занятость портов"),
        ("logs",    "показать журнал текущего или последнего экземпляра"),
    ]),
    ("Сборка и проверка", [
        ("rebuild", "пересобрать пакеты ROS 2 в src/ через colcon"),
        ("test",    "запустить проверки проекта через pytest"),
        ("clean",   "удалить артефакты colcon (build/, install/, log/)"),
    ]),
    ("Обслуживание", [
        ("update",  "получить изменения из ветки и переустановить cobot"),
        ("version", "показать версию cobot"),
        ("delete",  "удалить проект, Docker-образы, контейнеры и ROS 2"),
    ]),
]

_DESCRIPTION = "Lightweight Cobot"


# Кастомный обработчик --help, печатающий команды по категориям.
class _GroupedHelpAction(argparse.Action):
    """Заменяет стандартный вывод --help сгруппированным списком команд."""

    def __init__(self, option_strings, dest, default=None, required=False, help=None):
        super().__init__(
            option_strings=option_strings,
            dest=dest,
            nargs=0,
            default=default,
            required=required,
            help=help,
        )

    def __call__(self, parser, namespace, values, option_string=None):
        print("usage: cobot [-h] <command> ...\n")
        print(f"{_DESCRIPTION}\n")
        for group_title, commands in _GROUPS:
            print(f"{group_title}:")
            for cmd, help_text in commands:
                print(f"  {cmd:<22} {help_text}")
            print()
        print("options:")
        print("  -h, --help             показать эту справку и выйти")
        parser.exit()


def main():
    """Точка входа CLI cobot: разбор аргументов и вызов команды."""
    parser = argparse.ArgumentParser(
        prog="cobot",
        description=_DESCRIPTION,
        add_help=False,
    )
    parser.add_argument(
        "-h", "--help",
        action=_GroupedHelpAction,
        default=argparse.SUPPRESS,
        help="показать эту справку и выйти",
    )

    subparsers = parser.add_subparsers(dest="command", metavar="<command>")
    subparsers.required = True

    _register_commands(subparsers)

    args = parser.parse_args()

    # Устанавливаем обработчики SIGINT/SIGTERM и очистку atexit, чтобы один
    # сигнал аккуратно завершал только собственные подпроцессы экземпляра.
    from cobot import process, privilege

    process.install_signal_handlers()
    try:
        args.func(args)
    finally:
        privilege.stop_keepalive()


def _register_commands(subparsers):
    """Регистрирует все подкоманды; каждая устанавливает args.func на run()."""
    cmd_setup.register(subparsers)
    cmd_local_setup.register(subparsers)
    cmd_docker_setup.register(subparsers)
    cmd_doc_setup.register(subparsers)
    cmd_robot_setup.register(subparsers)
    cmd_run.register(subparsers)
    cmd_stop.register(subparsers)
    cmd_restart.register(subparsers)
    cmd_status.register(subparsers)
    cmd_doctor.register(subparsers)
    cmd_logs.register(subparsers)
    cmd_rebuild.register(subparsers)
    cmd_test.register(subparsers)
    cmd_update.register(subparsers)
    cmd_clean.register(subparsers)
    cmd_version.register(subparsers)
    cmd_delete.register(subparsers)


if __name__ == "__main__":
    main()
