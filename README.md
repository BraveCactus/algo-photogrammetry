# algo-photogrammetry

Программное обеспчение дипломного проекта: детекция ArUco-маркеров на видео прогона ОПУ,
оценка положения ротора через PnP и сравнение углов с эталоном.

## Назначение

- детекция ArUco на фото и видео (OpenCV, `cv2.aruco`);
- PnP каждого маркера (`SOLVEPNP_IPPE_SQUARE`) и общий `solvePnP` по маркерам ротора (`SOLVEPNP_SQPNP`, не менее двух маркеров);
- привязка к статору через опорный маркер, расчёт углов азимута и угла места;
- экспорт измерений (CSV/JSON) и сравнение с `rotor_angles_true.csv`.

Словарь, размер маркера, `K`, `dist` и `T_WC` берутся из `config/scene.json`
прогона. Основной сценарий — `main.ipynb`.

## Стек

Python ≥ 3.11, OpenCV 5, NumPy,
pandas, Matplotlib, ipykernel. Зависимости — `uv`.

## Структура

```text
src/
    config.py               пути data/ и output/
    model_config.py         разбор scene.json
    base/aruco_detector.py  детекция, solvePnP, отрисовка
    detectors/              фото и видео
    rotor_angles.py         углы ротора: PnP, phi/theta
    utils/aruco_generator.py
scripts/compare_results.py  сравнение с ground truth
main.ipynb                  основной сценарий
aruco_generation.ipynb      генерация PNG-меток
```

## Запуск

Из корня `algo-photogrammetry`:

```powershell
.\.venv\Scripts\jupyter.exe notebook main.ipynb
```

В `main.ipynb` задать `MODEL_CAMERA` и `RUN_ID` — имя папки в
`../output/runs/`. Результаты пишутся в `detection/` и `comparison/` прогона.
