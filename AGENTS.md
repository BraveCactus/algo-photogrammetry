# AGENTS.md — algo-photogrammetry

Локальные правила для Python-части проекта. Дополняет и уточняет
`../AGENTS.md` (общий контекст всего диплома) — при конфликте для файлов
внутри этого каталога действует этот файл, но физика, камеры, маркеры и
ground truth всё равно берутся из `../model-photogrammetry/`.

## Назначение

`algo-photogrammetry` — обработка изображений: детекция ArUco, PnP, расчёт
углов ротора ОПУ и сравнение с эталоном. Своей модели и своей сцены здесь нет:
входные данные приходят из прогона `../output/runs/<run_id>/`.

```text
../output/runs/<run_id>/
    config/scene.json ──► ModelConfig ──► K, dist, словарь, размер маркера
    videos/cam1.mp4   ──► VideoArucoDetector ──► detection/
    ground_truth/     ──► rotor_angles_true.csv ──► compare()
```

## Стек и окружение

| Компонент | Значение |
|---|---|
| Python | 3.14.3 в `.venv` (в `pyproject.toml` указано `>=3.11`) |
| OpenCV | `opencv-contrib-python` 5.0.0 (API `cv2.aruco.ArucoDetector`) |
| Прочее | NumPy, pandas, Matplotlib, ipykernel |
| Менеджер зависимостей | `uv` (`pyproject.toml`, `uv.lock` в `.gitignore`) |
| Тесты / CI | отсутствуют |
| Сборка пакета | отсутствует: `src` импортируется из корня каталога |

Запуск интерпретатора:

```powershell
cd D:\My\Projects\diplom\photogram\algo-photogrammetry
.\.venv\Scripts\python.exe -B -c "import cv2; print(cv2.__version__)"
```

Важно: ноутбуки делают `sys.path.append(Path.cwd())`, поэтому запускать их
нужно **из корня `algo-photogrammetry`**, иначе `from src...` не найдётся.

## Структура

```text
algo-photogrammetry/
    main.ipynb                  # основной сценарий: фото -> видео -> сравнение
    aruco_generation.ipynb      # генерация PNG-меток (пишет в текстуры модели)
    project-prompt              # ранний контекст, частично устарел
    CONTRIBUTING.md             # соглашение по коммитам
    pyproject.toml              # зависимости, dev-группа (ruff, mypy)
    src/
        config.py               # settings: пути data/, output/
        model_config.py         # ModelConfig: разбор scene.json
        rotor_angles.py         # углы ротора: PnP, Кабш, phi/theta
        base/aruco_detector.py  # ArucoDetect: детекция, solvePnP, отрисовка
        detectors/photo_detector.py   # одиночное фото
        detectors/video_detector.py   # видео, экспорт CSV/JSON/измерений
        utils/aruco_generator.py      # генерация меток
    scripts/compare_results.py  # сравнение с rotor_angles_true.csv
    data/                       # входные примеры (в .gitignore)
    output/                     # старые результаты (в .gitignore)
```

Это отдельный git-репозиторий (`origin` → GitHub `BraveCactus/photogrammetry`,
ветка `main`), а не часть репозитория `photogram`.

## Пайплайн

Основной путь (`main.ipynb`, ячейка «Видео»):

```text
video
  → cv2.aruco.detectMarkers            (ArucoDetect.detect)
  → углы 4x2 и ID
  → solvePnP на каждый маркер          (estimate_pose, SOLVEPNP_IPPE_SQUARE)
  → T_CM для опорного маркера 5        (reference)
  → общий solvePnP по углам маркеров ротора
  → T_CR
  → T_SR = T_SM · (T_CM_ref)^(-1) · T_CR
  → phi, theta (angles_from_rotation)
  → rotor_angles_measured.csv
  → compare() с ground_truth/rotor_angles_true.csv
```

Соответствие коду:

| Шаг | Функция |
|---|---|
| чтение конфигурации | `ModelConfig.from_json` |
| проверка видео | `ModelConfig.validate_video` |
| параметры детектора | `ModelConfig.detector_kwargs` |
| покадровая обработка | `VideoArucoDetector.process` |
| поза одного маркера | `ArucoDetect.estimate_pose` |
| углы ротора через PnP | `rotor_angles.angles_from_projection_pnp` |
| запасной путь через Кабша | `rotor_angles.angles_from_world_corners` + `fit_rigid` |
| сравнение | `scripts.compare_results.compare` |

Ключевая настройка в `main.ipynb`:

```python
detector_kwargs = model.detector_kwargs(MODEL_CAMERA)
detector_kwargs["world_from_camera"] = None
detector_kwargs["reference_marker_id"] = 5
```

То есть внешняя поза камеры **не используется**, привязка идёт через опорный
маркер статора `5`. Если задать `world_from_camera` (то есть `T_WC` из
`scene.json`), привязка будет по камере — это отладочный режим, а не основной.

## Углы

```text
phi   = atan2(-R_SR[0, 1], R_SR[1, 1])
theta = atan2( R_SR[2, 0], R_SR[2, 2])
```

Реализация — `rotor_angles.angles_from_rotation`. Это соглашение всей модели;
не менять формулы и не «улучшать» их без сверки с `model-photogrammetry` и
тестовым прогоном — иначе сравнение с ground truth теряет смысл.

Метрики сравнения: `mean_abs`, `median_abs`, `RMSE`, `max_abs` (в градусах).

## Системы координат

Используется соглашение `T_AB`: переход из системы `B` в систему `A`.

- `W` — мир (совпадает со статором, `T_WS = I`);
- `S` — статор, `R` — ротор, `M` — маркер, `C` — камера.

Важные места:

1. `scene.json` хранит `T_WC` (камера → мир) и `T_RM` / `T_SM` (маркер → тело).
2. Blender-камера (`+Y` вверх, `-Z` вперёд) и OpenCV-камера (`+Y` вниз,
   `+Z` вперёд) отличаются. Переход — `MODEL_CAM_TO_CV = diag(1, -1, -1, 1)`
   (`video_detector.py`). Имя константы читается наоборот: умножение слева
   переводит координаты **из** OpenCV-кадра **в** Blender-кадр модели.
3. Поэтому `camera_corners.csv` содержит координаты углов в Blender-соглашении
   (`Z_C < 0`) — так они сопоставимы с `ground_truth/camX/camera_corners.csv`
   из `export_ground_truth.m`. Это ожидаемое поведение, а не баг.
4. `world_corners.csv` считается через `world_transform` (`T_WC · D`) или через
   `inv(T_CM_ref)` — в обоих случаях результат в мире `W`.

## Форматы данных

Писать/читать только эти имена и колонки: их разбирают
`compare_results.py`, скрипты отчётов и MATLAB-часть.

Выход детекции (`detection/`):

| Файл | Разделитель / кодировка | Содержимое |
|---|---|---|
| `cam1.mp4` | — | аннотированное видео |
| `cam1.csv` | `;`, utf-8-sig | статистика: кадры, найденные ID, мс/кадр |
| `cam1_poses.csv` | `;`, utf-8-sig | позы маркеров, колонки `POSE_COLUMNS` |
| `cam1_poses.json` | utf-8 | то же по кадрам, `frames[].markers[]` |
| `measurements/cam1/projections.csv` | `,`, utf-8, LF | `frame, t, camera, marker_id, visible, u0..v3` |
| `measurements/cam1/camera_corners.csv` | `,`, utf-8, LF | `x0..z3` в СК камеры (Blender) |
| `measurements/cam1/world_corners.csv` | `,`, utf-8, LF | `x0..z3` в мире |
| `measurements/cam1/rotor_angles_measured.csv` | `,` | `frame, t, camera, phi_rad, theta_rad, phi_deg, theta_deg, n_points, rms_m` |

Списки колонок — константы `POSE_COLUMNS`,
`MEASUREMENT_PROJECTION_COLUMNS`, `MEASUREMENT_CORNER_COLUMNS`
в `video_detector.py`. Добавлять колонки можно только в конец и синхронно
обновляя потребителей.

Сравнение (`comparison/cam1/`): `angles.csv`, `angles.png`,
`angle_errors_hist.png`, `summary.txt`.

Смешение кодировок (`utf-8-sig` + `;` для «человеческих» CSV и `utf-8` + `,`
для измерений) сделано намеренно ради Excel и совместимости с моделью —
сохранять как есть.

## Конфигурация прогона

`ModelConfig` читает из `scene.json`:

- `dictionary` — имя словаря (`DICT_4X4_50` и т.п.), резолвится через `cv2.aruco`;
- `markers[]` — `id`, `body`, `size`, `T_RM`, `T_SM`, `corners_local`;
- `cameras[]` — `name`, `resolution`, `K`, `dist`, `T_WC`;
- `render.fps`.

Текущее состояние `../model-photogrammetry/sim2blender/scene.json`:
12 маркеров, `DICT_4X4_50`, размер полезной площади `0.03 м`, камеры
`cam1..cam3` по `2448×2048`, `fps = 30`. В `../AGENTS.md` может быть указан
`DICT_7X7_250` — это описание другой конфигурации; **истина всегда в
`config/scene.json` конкретного прогона**, а не в документации.

## Правила изменения кода

1. Не менять формулы `phi`/`theta` и соглашение `T_AB` без сверки с моделью.
2. В общий PnP идут только маркеры с `body == "Rotor"`
   (`load_marker_corners`). Опорный маркер `5` — статорный, его нельзя
   добавлять в object points.
3. Порядок углов в `corners_local` (`T_RM · corners_local`) должен совпадать с
   порядком углов, который отдаёт OpenCV (TL, TR, BR, BL). Менять порядок
   в `scene.json` нельзя без проверки.
4. Основной путь расчёта углов — `angles_from_projection_pnp`. Кабш
   (`angles_from_world_corners`) — резервный, только при заданной `T_WC`
   и отсутствии опорного маркера.
5. Новые результаты — в `../output/runs/<run_id>/…`, а не в `output/` этого
   каталога (там лежат устаревшие артефакты).
6. `output/` и `data/` в `.gitignore`: не коммитить видео, кадры, CSV, PNG.
7. Публичные функции — с типизацией и кратким docstring на русском; стиль
   `params:` / `returns:` как в существующих модулях.
8. Пути — только через `pathlib.Path`; жёсткие абсолютные пути не добавлять.
9. Не подключать `cv2.imshow` в основной сценарий: ноутбук рассчитан на
   вывод через matplotlib (параметр `show=False`).
10. При изменении формата CSV/JSON обновить `compare_results.py` и
    соответствующий раздел этого файла.
11. Правки должны быть минимальными для текущей задачи: менять только то, что
    нужно для её решения, без попутных рефакторингов, переименований и
    переформатирования соседнего кода.

## Качество кода

```powershell
.\.venv\Scripts\python.exe -B -m ruff check src scripts
.\.venv\Scripts\python.exe -B -m mypy src
```

Использовать `python -m`, потому что trampoline-обёртки
`.venv\Scripts\ruff.exe` и `mypy.exe` под uv могут падать с
`failed to canonicalize script path`.

Текущий фон (не увеличивать):

- `ruff` — 2 замечания в `src/utils/aruco_generator.py`
  (`RUF013` неявный `Optional` у `name`, `RUF046` лишний `int(round(...))`);
- `mypy` — 3 ошибки: нет стабов `pandas`, `runs.angles_from_projection_pnp`
  присваивает `ndarray | None`, и тот же `name: str = None`.

Тестов нет. Минимальная проверка изменений — прогнать `main.ipynb` на реальном
прогоне и убедиться, что `rotor_angles_measured.csv`, `angles.csv` и
`summary.txt` создаются, а метрики не деградировали.

## Коммиты

Следовать `CONTRIBUTING.md`: Conventional Commits, заголовок на английском,
с маленькой буквы, без точки, в повелительном наклонении
(`feat(detector): add global PnP rotor angles`).

## Эксперименты и результаты

- Прогоны: `../output/runs/<run_id>/` (`run.json`, `config/`, `ground_truth/`,
  `frames/`, `videos/`, `detection/`, `comparison/`). Не перезаписывать.
- Сводные материалы: `../report_assets/varying_*` (Markdown + PNG),
  отчёт — `../theory-photogrammetry/REPORT.md`.
- В `main.ipynb` перед запуском проверять `MODEL_CAMERA` и `RUN_ID`;
  `RUN_ID` — имя существующей папки в `../output/runs/`.
- Вывод в отчёт — на русском; названия экспериментов в папках прогонов
  исторически на русском, кириллица в путях допустима, но новые пути лучше
  делать латиницей.

## Чек-лист перед изменением

1. Прочитать `../AGENTS.md` и этот файл.
2. Проверить `RUN_ID`, `MODEL_CAMERA`, `config/scene.json` прогона.
3. Понять слой: детекция, PnP, экспорт измерений, сравнение, отчёт.
4. Не трогать формулы углов и соглашения координат без сверки с моделью.
5. После правки: `ruff`, `mypy`, прогон `main.ipynb`, сравнение метрик
   с предыдущим прогоном, при необходимости — обновление отчёта
   и `report_assets`.
