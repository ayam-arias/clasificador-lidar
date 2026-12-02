# Clasificador LiDAR · versión local con GPU

Corre todo el ecosistema GeoIAN en tu PC y procesa las nubes con la **tarjeta gráfica NVIDIA** (CuPy + CUDA) o, si no hay, con la CPU (NumPy). Nada sale de tu computador: el servidor sólo escucha en `127.0.0.1`.

## Inicio rápido (Windows)

1. Instala [Python 3.10+](https://www.python.org/downloads/) (marca *Add python.exe to PATH*) y, opcional, [Git](https://git-scm.com/download/win).
2. Doble clic en `local\clonar_ecosistema.bat` → deja `visor-bim`, `mensuralab`, etc. junto a `clasificador-lidar` (opcional, para usarlos sin internet).
3. Doble clic en `local\iniciar_local.bat` → la primera vez instala dependencias (y CuPy si detecta una NVIDIA) y abre `http://localhost:8765/clasificador-lidar/`.

En la barra superior verás **"Motor local · GPU NVIDIA …"**. Marca *Procesar con el motor local* en el paso 1 y el máximo de puntos sube a 20–60 millones.

## Qué hace cada archivo

| Archivo | Función |
|---|---|
| `servidor_geoian.py` | Sirve los visualizadores (carpetas hermanas) y la API `/api/estado` y `/api/clasificar`. Si un visor no está clonado, redirige a GitHub Pages. |
| `motor_gpu.py` | Clasificación vectorizada (mismo código en GPU o CPU): aéreo con filtro morfológico progresivo (Zhang et al., 2003), batimetría (40/41/43) y terrestre/SLAM por PCA por vóxel (Weinmann et al., 2015). |
| `entrenar_modelo.py` | Entrena un bosque aleatorio (scikit-learn, todos los núcleos) con nubes ya clasificadas y lo guarda en el mismo `.json` que usa el navegador; también aplica un modelo a nubes nuevas (`aplicar`). |
| `geoian_lidar.py` | Procesamiento por lotes sin navegador: `python geoian_lidar.py C:\vuelos\*.laz --modo als`. Escribe LAS conservando atributos. |
| `iniciar_local.bat` / `clonar_ecosistema.bat` | Lanzadores para Windows. |

## GPU

- Requiere tarjeta NVIDIA con controlador reciente (CUDA 12). Comprueba con `nvidia-smi`.
- Si tu CUDA es 11.x: `python -m pip install cupy-cuda11x`.
- Sin NVIDIA (Intel/AMD/Mac) todo funciona igual en CPU; el navegador sigue usando la GPU para dibujar (WebGL).

## Referencias

Weinmann, M., Jutzi, B., Hinz, S., & Mallet, C. (2015). Semantic point cloud interpretation based on optimal neighborhoods, relevant features and efficient classifiers. *ISPRS Journal of Photogrammetry and Remote Sensing, 105*, 286–304. https://doi.org/10.1016/j.isprsjprs.2015.01.016

Zhang, K., Chen, S.-C., Whitman, D., Shyu, M.-L., Yan, J., & Zhang, C. (2003). A progressive morphological filter for removing nonground measurements from airborne LIDAR data. *IEEE Transactions on Geoscience and Remote Sensing, 41*(4), 872–882. https://doi.org/10.1109/TGRS.2003.810682
