# Clasificador LiDAR · GeoIAN

Aplicación web para **clasificar, segmentar y dibujar planos** desde nubes de puntos LiDAR, directamente en el navegador (sin instalar nada y sin subir los datos), con una **versión local que usa la GPU** de tu PC.

**Abrir:** https://ayam-arias.github.io/clasificador-lidar/ · módulos directos: [`#als`](https://ayam-arias.github.io/clasificador-lidar/#als) · [`#bati`](https://ayam-arias.github.io/clasificador-lidar/#bati) · [`#tls`](https://ayam-arias.github.io/clasificador-lidar/#tls)

## Módulos

| Módulo | Para qué datos | Qué clasifica |
|---|---|---|
| ✈ **LiDAR aéreo** | Avión o dron (ALS/ULS) | Ruido (7/18), suelo (2), vegetación por altura (3/4/5), edificación por planaridad (6) |
| 🌊 **Batimetría** | LiDAR topobatimétrico (láser verde) | Superficie de agua (41), fondo (40), objetos sumergidos (43), ruido de la columna de agua; zona terrestre con el flujo aéreo. Corrección opcional por refracción (n = 1,33) |
| 🛰 **Terrestre / SLAM** | TLS, MLS, mochila SLAM | Filtro estadístico SOR, piso (2), muros/fachadas (65), cielos/aleros (19), postes (64), vegetación (3-5) por PCA local |
| ⚡ **Red eléctrica** | ALS/ULS de líneas de transmisión y distribución | Torres (15), conductores (14), cable de guardia (13), catenaria por vano, flecha, distancia al suelo y **distancias de seguridad a la vegetación** (zonas crítico / alerta), al estilo LiPowerline |

Cada módulo trae una **demo sintética con verdad de terreno** (Los Aromos, Laguna costera, Calle urbana) para practicar y medir la concordancia.

## Herramientas

| Paso | Función |
|---|---|
| 0 · Cargar | LAS 1.0–1.4 (formatos 0–10), LAZ, XYZ/PNEZD/PENZD/CSV. Submuestreo configurable. |
| 1 · Clasificar | Parámetros transparentes por módulo; en el navegador (Web Worker) o en el **motor local GPU**. |
| 3 · Visor | Planta (MDS), 3D con **Eye-Dome Lighting**, vistas Planta/N/E/Iso, captura PNG, **corte por cota**, colores por clase, cota, cota sombreada, intensidad, RGB, n° de retorno, altura sobre el suelo, profundidad y objeto. Selección por clic, rectángulo, lazo, corte o Shift + arrastrar en 3D; reclasificación con deshacer. Herramienta **Medir** (distancia, azimut, área, perímetro). |
| 4 · Perfiles y planos | **Corte rápido A-B**; **perfil longitudinal** sobre un eje polilínea con kilometraje, guitarra (cota terreno, rasante, corte/relleno, distancia), **rasante editable** con pendientes y áreas de corte/relleno; **perfiles transversales** cada *n* m. |
| 6 · Segmentación | Objetos individuales: edificios, muros, postes, torres, cables, estructuras elevadas y objetos sumergidos por componentes conexas; **árboles por cuencas** sobre el modelo de altura de copas. Lista navegable de objetos. |
| 7 · Exportar | Nube: LAS (1.4 formato 6/7 si hay clases > 31), PNEZD, LandXML, script .scr, bitácora. **Geometrías**: GeoJSON, **Shapefile (.zip con .prj)**, DXF R12 3D, KML (huellas con altura, copas, cimas, postes, muros, cables, cuerpos de agua, curvas de nivel e isóbatas, eje, perfil y transversales). **Rásters** MDT/MDS/MAC (.asc). **Planos**: perfil longitudinal en PNG/DXF/CSV/LandXML (eje + perfil + rasante para Civil 3D) y lámina de transversales DXF. **Modelo LOD1 .glb**. |
| 8 · Red eléctrica | Torres por continuidad vertical con verificación topológica (los cables llegan bajo su cima), vanos por árbol de expansión mínima, **RANSAC de parábola** por fase en cada vano, cable de guardia, flecha, ajuste RMS y cobertura; distancias 3D de vegetación y edificios a cada conductor con zonas navegables e informe CSV. Exporta torres, conductores 3D y zonas de peligro (GeoJSON, SHP, DXF, KML, GLB). |
| 9 · Entrenamiento con IA | **Bosque aleatorio** con 24 rasgos multiescala (linealidad, planaridad, dispersión, verticalidad, eigenentropía y densidad en 1, 2 y 4 m; HAG; columna; intensidad; retorno). Entrena con la clasificación actual o la del archivo, valida en **teselas espaciales de prueba**, muestra la importancia de cada rasgo y guarda/carga el modelo `.json`. Para nubes grandes: `local/entrenar_modelo.py` (scikit-learn) produce el mismo formato. |
| Evaluación | Matriz de confusión, precisión, exhaustividad, F1 e IoU por clase, mIoU, macro-F1 y exactitud global contra la referencia; exporta CSV. |
| BIM | Botón **Abrir en Visor BIM ↗**: envía el modelo LOD1 (edificios extruidos, árboles, postes, muros, agua y terreno) al [Visor BIM GeoIAN](https://ayam-arias.github.io/visor-bim/), con sus atributos en la ficha. |

## Ejecutar en local con GPU

```
Documentos/GITHUB/
├── clasificador-lidar/      ← este repositorio
│   └── local/iniciar_local.bat   doble clic: instala, detecta NVIDIA (CuPy) y abre http://localhost:8765/clasificador-lidar/
├── visor-bim/               ← opcional (local/clonar_ecosistema.bat los descarga todos)
└── ...
```

Detalle en [`local/README.md`](local/README.md). Procesamiento por lotes sin navegador: `python local/geoian_lidar.py C:\vuelos\*.laz --modo als`.
Entrenar un modelo de IA con nubes grandes y aplicarlo: `python local/entrenar_modelo.py entrenar linea_etiquetada.las --salida modelo.json` y `python local/entrenar_modelo.py aplicar modelo.json nueva.laz`.

## Estructura

```
index.html · css/app.css
js/app.js          interfaz, planta, selección, perfiles, exportación, puente BIM
js/classify.js     flujo aéreo (también en Node)
js/analysis.js     batimetría, terrestre/SLAM, segmentación, rásters, curvas, geometrías, demos
js/powerline.js    red eléctrica: torres, conductores (RANSAC), distancias de seguridad, demo 2×220 kV
js/training.js     rasgos multiescala, bosque aleatorio, validación espacial y métricas
js/perfil.js       eje, perfil longitudinal, rasante, transversales
js/exportgeo.js    GeoJSON, Shapefile, DXF, KML, LandXML, ASC, GLB, ZIP
js/viewer3d.js     visor 3D (three.js) con EDL
js/lasio.js        lectura/escritura LAS 1.2/1.4, LAZ y texto
js/ecosistema.js   barra de enlaces a todos los visualizadores GeoIAN
local/             servidor local, motor GPU (CuPy/NumPy), CLI por lotes, entrenador de modelos
vendor/            three.js r187 (MIT) y laz-perf 0.0.7 (Apache-2.0)
```

## Notas

- Parámetros en **metros**; si la nube está en pies la app lo avisa.
- Algoritmos didácticos y transparentes: valida con PDAL, LAStools o CloudCompare antes de producción.
- Sin servidor local, ábrelo desde GitHub Pages o `python -m http.server` (no con doble clic en el archivo).

## Referencias

Awrangjeb, M. (2019). Extraction of power line pylons and wires using airborne lidar data at different height levels. *Remote Sensing, 11*(15), 1798. https://doi.org/10.3390/rs11151798

Breiman, L. (2001). Random forests. *Machine Learning, 45*(1), 5–32. https://doi.org/10.1023/A:1010933404324

Geurts, P., Ernst, D., & Wehenkel, L. (2006). Extremely randomized trees. *Machine Learning, 63*(1), 3–42. https://doi.org/10.1007/s10994-006-6226-1

Melzer, T., & Briese, C. (2004). Extraction and modeling of power lines from ALS point clouds. En *Proceedings of the 28th Workshop of the Austrian Association for Pattern Recognition* (pp. 47–54). Österreichische Computer Gesellschaft.

American Society for Photogrammetry and Remote Sensing. (2019). *LAS specification 1.4 – R15*. ASPRS. https://www.asprs.org/wp-content/uploads/2019/07/LAS_1_4_r15.pdf

Axelsson, P. (2000). DEM generation from laser scanner data using adaptive TIN models. *International Archives of Photogrammetry and Remote Sensing, 33*(B4), 110–117.

Boucheny, C. (2009). *Interactive scientific visualization of large datasets: Towards a perceptive-based approach* [Tesis doctoral, Université Joseph Fourier]. HAL. https://theses.hal.science/tel-00438464

Popescu, S. C., & Wynne, R. H. (2004). Seeing the trees in the forest: Using lidar and multispectral data fusion with local filtering and variable window size for estimating tree height. *Photogrammetric Engineering & Remote Sensing, 70*(5), 589–604. https://doi.org/10.14358/PERS.70.5.589

Rusu, R. B., Marton, Z. C., Blodow, N., Dolha, M., & Beetz, M. (2008). Towards 3D point cloud based object maps for household environments. *Robotics and Autonomous Systems, 56*(11), 927–941. https://doi.org/10.1016/j.robot.2008.08.005

Weinmann, M., Jutzi, B., Hinz, S., & Mallet, C. (2015). Semantic point cloud interpretation based on optimal neighborhoods, relevant features and efficient classifiers. *ISPRS Journal of Photogrammetry and Remote Sensing, 105*, 286–304. https://doi.org/10.1016/j.isprsjprs.2015.01.016

Zhang, K., Chen, S.-C., Whitman, D., Shyu, M.-L., Yan, J., & Zhang, C. (2003). A progressive morphological filter for removing nonground measurements from airborne LIDAR data. *IEEE Transactions on Geoscience and Remote Sensing, 41*(4), 872–882. https://doi.org/10.1109/TGRS.2003.810682

## Uso de IA

Parte del código y de los textos se desarrolló con asistencia de Claude (Anthropic). El autor es responsable del contenido.

## Cómo citar

Arias-Carrasco, I. (2026). *Clasificador LiDAR GeoIAN* (Versión 2.0.0) [Software]. GitHub. https://github.com/ayam-arias/clasificador-lidar

GitHub también entrega la cita en APA y BibTeX con el botón "Cite this repository".

---
© 2026 Ian Arias Carrasco · **GeoIAN** · Licencia MIT ·
[Sitio](https://ayam-arias.github.io) · [Visor BIM](https://ayam-arias.github.io/visor-bim/) · [LinkedIn](https://www.linkedin.com/in/ian-arias) · [Instagram @_geoia.n](https://www.instagram.com/_geoia.n) · [GitHub](https://github.com/ayam-arias) · [Correo](mailto:ian.arias.carrasco@gmail.com)
