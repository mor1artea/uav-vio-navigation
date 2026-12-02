# Базовий запуск симулятора — PASS

2 грудня 2026, Київ. Чистий worktree `fix/tracker-validation-tools` на `aa808129cc3b6527cfe89a1e2414a99737d2fca7`. Запущено штатний статичний сценарій `docker-lab/runtime/in-container.sh small` на підтвердженому образі `uav-vio-lab:gRGFWWYi` за SHA-256, з read-only джерелами та `--network none`. Конфігурація статичного сценарію видаляє ArduPilotPlugin з копії моделі та перевіряє локальні ресурси. Поточний дозвіл охоплює цей ізольований сценарій. Tracker і world патчі залишилися поза запуском. SITL, автопілот, політ і VIO forwarding не запускалися.

- Gazebo Harmonic 8.15.0. Підтверджено NVIDIA EGL / OpenGL 4.6.
- Контрольна камера видала неоднорідний RGB-кадр 64×48. Штатний генератор створив статичний світ із 4 плитками, SDF Valid. `/vio/camera` видала неоднорідний RGB-кадр 640×480.
- Обидва Gazebo сервери отримали плановий SIGTERM і записали завершення render thread/server. Штатний wrapper не експортує окремі коди процесів Gazebo. Docker зафіксував `exited`, `ExitCode=0`, `Running=false`, `Pid=0`, `OOMKilled=false`; контейнер видалено. Загальний exit 0.
- Попередження про fallback до 127.0.0.1 у контейнері без мережі та `gz_frame_id` збережено повністю. Початковий доступ до Docker у стандартному sandbox повернув `permission denied while trying to connect to the docker API at unix:///var/run/docker.sock`. Дозволений запуск пройшов без зміни прав сокета.

Повний вивід launcher і контейнера — [startup.log](startup.log). Повний stdout/stderr обох Gazebo процесів — [gazebo.log](gazebo.log). Діагностика — [errors.log](errors.log). Статус Phase 1 — **HOLD**; інтегрована навігація поза межами цього smoke.

## Копія для команди

У журналах приховано UUID GPU та ім’я локального користувача в абсолютних шляхах. Оригінальні артефакти залишилися локально. Публікаційний ZIP містить ті самі копії, що й цей каталог.
