# Spec Delta

## Purpose

Терминальное управление. Обеспечить предсказуемый запуск, диагностику и управление процессами в общей системе управления KUKA LBR iiwa 7 R800.

## ADDED Requirements

### Requirement: Без вопросов

Система SHALL использовать конфиг при cobot run и открывать меню только по --interactive.

#### Scenario: Без вопросов — stdin закрыт, выбран docker --simulate --headless --no-cameras

- **WHEN** stdin закрыт, выбран docker --simulate --headless --no-cameras
- **THEN** нет запроса ввода, дисплея и камер; файл настроек прежний.

### Requirement: Режимы

Система SHALL поддерживать local и docker с web, --gui, --headless, опциональным --rviz и --no-cameras.

#### Scenario: Режимы — конфиг содержит реальный режим без явного подтверждения в текущем вызове

- **WHEN** конфиг содержит реальный режим без явного подтверждения в текущем вызове
- **THEN** нет подключения к FRI; конфликтующие ключи отклонены до старта.

### Requirement: Команды

Система SHALL предоставлять setup, local-setup, docker-setup, robot-setup, run, stop, restart, status, doctor, rebuild, update, test, logs, clean, version.

#### Scenario: Команды — doctor обнаруживает занятый порт или отсутствующий компонент

- **WHEN** doctor обнаруживает занятый порт или отсутствующий компонент
- **THEN** выводит причину и действие на русском, возвращает ненулевой код; повторный stop не затрагивает чужие процессы.
