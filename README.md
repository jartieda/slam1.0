# 3D SLAM 1.0

Implementación histórica de SLAM visual monocular desarrollada en C/C++.
La versión documentada combina seguimiento de características, actualización
de un mapa 3D, estimación de la pose de la cámara y salida de resultados.

El proyecto original corresponde a 2008. La compilación Linux se ha adaptado
a OpenCV 4; los archivos de compilación históricos de Windows no se han
actualizado.

## Estado actual de los archivos

Las fuentes C/C++ sí estaban disponibles, aunque no como archivos normales:
se conservaban dentro de las páginas `*-source.html` generadas por Doxygen.
Se han restaurado 34 archivos en `src/` (17 `.cpp` y 17 `.h`) y 2 fuentes
principales en `test1/`. Se han recuperado las líneas finales omitidas en la
extracción original.

La arquitectura y las firmas de clases pueden consultarse en la documentación
Doxygen generada en [`../html/index.html`](../html/index.html). Esa documentación
incluye también el código fuente almacenado en ese momento.

> Las rutas absolutas de Doxygen, Visual Studio/Code::Blocks, Java y OpenCV
> hacen referencia a equipos anteriores y deben considerarse obsoletas.

## Arquitectura

El programa se organiza alrededor de un conjunto de objetos enlazados en
tiempo de ejecución:

```text
Secuencia de vídeo o imágenes
          |
          v
CTracker / CTracker_surf / CTracker_harris
          |
          v
CMap + CElempunto + CUpdater
          |
          v
CModelCam + CDataCam
          |
          v
CEstimator
  |- CKalman
  |- CParticleFilter
          |
          v
CDataOut -> archivos, imágenes y visualización
```

### Componentes principales

| Clase | Responsabilidad |
|---|---|
| `CDataCam` | Parámetros intrínsecos y extrínsecos de la cámara, matriz de distorsión y pose relativa. |
| `CModelCam` | Modelo pin-hole, proyección de puntos 3D a la imagen y cálculo de Jacobianos. |
| `CMap` | Contenedor del mapa mediante una lista de `CElempunto`. |
| `CElempunto` | Punto del mapa y sus parámetros inversos: posición, profundidad inversa y ángulos. |
| `CTracker` | Interfaz abstracta de seguimiento. |
| `CTracker_surf` | Seguimiento mediante SURF. |
| `CTracker_harris` | Seguimiento mediante puntos de Harris. |
| `CTrackerFile` | Variante o fuente de correspondencias basada en archivo. |
| `CUpdater` | Alta, eliminación y actualización de puntos; incluye búsqueda de esquinas y RANSAC. |
| `CEstimator` | Interfaz abstracta de filtrado y estimación. |
| `CKalman` | Implementación con filtro de Kalman extendido y actualización dinámica de matrices. |
| `CParticleFilter` | Variante alternativa basada en filtro de partículas. |
| `CModel` / `CFreeCam` | Modelo abstracto y modelo concreto del movimiento de la cámara sin odometría. |
| `CDataOut` | Dibujado de la escena y exportación de características, fotogramas y pose de cámara. |
| `CSurf` | Implementación integrada de detección y descripción SURF. |

## Flujo de ejecución

La prueba principal documentada es `test1/test2.cpp`. Su flujo era:

1. Leer `config.xml`.
2. Instanciar el tracker configurado: Harris o SURF.
3. Instanciar cámara, modelo pin-hole, mapa, actualizador, estimador y salida.
4. Conectar los objetos mediante llamadas `setMap`, `setDataCam`,
   `setModelCam`, `setTracker` y `setModel`.
5. Definir los parámetros intrínsecos de la cámara.
6. Abrir un vídeo con `cvCreateFileCapture` o una secuencia de imágenes.
7. Inicializar los puntos visibles y crear el estado del filtro.
8. En cada iteración:
   - copiar el fotograma anterior;
   - obtener el siguiente fotograma;
   - proyectar los puntos del mapa;
   - emparejar características;
   - marcar como no visibles los puntos fuera de la zona de seguimiento;
   - ampliar las matrices del filtro;
   - ejecutar predicción;
   - proyectar de nuevo;
   - rechazar proyecciones fuera de la imagen o detrás de la cámara y
     correspondencias mediante distancia de Mahalanobis (umbral chi-cuadrado
     del 99 % para dos dimensiones) y un límite de 150 píxeles;
   - ejecutar corrección;
   - añadir puntos hasta el límite disponible y actualizar el mapa, siempre
     que quede alguna observación aceptada;
   - guardar y mostrar resultados.
9. Salir al pulsar Escape.

La ejecución espera un evento de teclado entre iteraciones mediante
`cvWaitKey(0)`.
Si no quedan observaciones aceptadas, el filtro continúa con el estado
predicho y aplaza la inicialización de nuevos puntos hasta recuperar una
observación; esto no supone que la cámara se haya localizado correctamente.
Los puntos no visibles permanecen en el mapa para intentar recuperarlos.
El rastreador SURF histórico busca correspondencias dentro de 50 píxeles de
la proyección predicha; por ello, el número de observaciones aceptadas no
demuestra por sí solo que el seguimiento o la trayectoria sean correctos.

Para Rozas4 se utilizan de forma experimental `fx=fy=1150`, `cx=320`,
`cy=240` y distorsión cero en `test1/test2.cpp`. Estos valores no son una
calibración medida y se aplican también a cualquier otra secuencia. Los
valores anteriores eran `fx=837.9529`, `fy=838.6889`, `cx=315.5322` y
`cy=277.6592`. En una prueba con Rozas4 el filtro perdió todas las
observaciones a partir del fotograma 88; la trayectoria posterior no es
fiable.

## Configuración

El programa busca `config.xml` en el directorio de trabajo. Los campos
principales son:

```xml
<slam>
    <tracker>tracker_surf</tracker>
    <data>ruta-a-las-imagenes/image%04d.png</data>
    <gui>false</gui>
</slam>
```

- `tracker`: selecciona `tracker_surf` o `tracker_harris`.
- `data`: patrón usado por `sprintf` para cargar una secuencia de imágenes.
- `gui`: admite una interfaz Java cuando se activa la compilación JNI, aunque
  esta integración estaba deshabilitada mediante `JAVA_GUI`.
- `frame_increment`, `waitkey` y `tests/ransac` aparecen en una configuración
  posterior incluida en el archivo raíz, pero no forman parte completa de la
  entrada documentada por `test2.cpp`.
- `resdir`: indica un directorio histórico de resultados.
- `vehicle`: permite configurar una cámara libre con datos externos.

También existen variantes específicas:

- `config.xml`: configuración principal actual del archivo.
- `Linux_config.xml`: rutas de datos Linux.
- `Win_config.xml`: rutas de datos Windows.

En `test2.cpp`, `KALMAN` está definido y `LINUX` está definido; por tanto, la
rama usada originalmente prefería `CKalman` y visualización mediante
gnuplot. La rama `CParticleFilter` existía pero estaba desactivada.

## Compilación

El proyecto incluye varios sistemas históricos:

- `Makefile`: GNU Make para Linux con OpenCV 4 y GSL.
- `Makefile.win`: MinGW/Dev-C++ para Windows.
- `slam.cbp`: proyecto Code::Blocks.
- `slam.dev`, `slam.workspace`, `slam.layout`: archivos Dev-C++/Code::Blocks.
- `Doxyfile`: generación de documentación Doxygen.

### Makefile Linux

Los objetos declarados son:

```text
datacam estimator map particlefilter tracker_surf tracker_harris
xmlParser dataout freecam modelcam surf updater elempunto kalman
model tracker
```

En Ubuntu, instale las dependencias y compile:

```sh
sudo apt install build-essential pkg-config libopencv-dev libgsl-dev
make
make check
```

Esto genera `slam` en el directorio principal; los archivos intermedios `.o`
y `.d` se guardan en `build/`. `make clean` elimina los archivos de compilación,
pero no los resultados de `output/`.
`make check` verifica proyección, derivadas de rotación
sin distorsión, seguimiento Harris y SURF, covarianza de nuevos puntos y
rechazo de observaciones, además del cambio de tamaño de matrices Kalman.
La interfaz JNI sigue desactivada; el Makefile no enlaza Java.

### Code::Blocks/Windows

`slam.cbp` y `Makefile.win` esperan:

- OpenCV antiguo en `C:\Archivos de programa\OpenCV`;
- Dev-C++ o MinGW antiguo;
- JDK 1.6;
- bibliotecas `cv`, `cxcore`, `highgui`, `cvaux`, `cvcam` y otras.

Las carpetas y nombres de estas bibliotecas ya no coinciden con las
distribuciones modernas de OpenCV.

## Dependencias históricas

- OpenCV 4: se mantienen las partes disponibles de la API C histórica
  (`IplImage`, `CvMat`, `CvCapture`, `CvSeq`) y se usa la API C++ para
  operaciones eliminadas, incluida la lectura y escritura de imágenes.
- GSL y GSL CBLAS.
- Java/JNI solo para la interfaz gráfica experimental, desactivada.
- GNU Make, MinGW/Dev-C++, Code::Blocks y Doxygen.
- gnuplot opcional para representar el mapa y la trayectoria en Linux.

El código no usa el sistema moderno de CMake ni un gestor de dependencias.

## Entrada y salida

### Entrada

La entrada puede ser:

- un archivo de vídeo pasado como primer argumento;
- una secuencia de imágenes definida por `config.xml`;
- una secuencia o correspondencias cargadas por una implementación de tracker
  `CTrackerFile`.

No se proporciona actualmente un conjunto de datos dentro de esta carpeta.

### Ejecución histórica

Una ejecución equivalente a la documentada sería:

```sh
./slam <archivo-de-video>
```

O, si se usa el patrón de imágenes desde `config.xml`:

```sh
./slam
```

Actualice las rutas de `config.xml` antes de ejecutar. Se requiere una sesión
gráfica; el programa espera una tecla en cada iteración. En Linux intenta
usar `/usr/bin/gnuplot` para la visualización.

### Salidas

El programa crea `output/` en el directorio desde el que se ejecuta y guarda
allí los resultados. Una nueva ejecución sobrescribe los archivos que vuelva
a generar, pero no elimina los de ejecuciones anteriores.

- fotogramas anotados `frame*.png`;
- posiciones de cámara en `cam.txt`;
- características y disparidades;
- mapas o puntos exportados a `disp*.txt`;
- covarianzas `cov*.tif` y listas de puntos `frame*.txt`;
- representación opcional mediante gnuplot.

La salida de consola no se redirige automáticamente. Para guardarla también en
ese directorio, créelo antes de ejecutar: `mkdir -p output && ./slam > output/out.txt`.

## Documentación del código

- Doxygen principal: [`../html/index.html`](../html/index.html)
- Lista de clases: [`../html/annotated.html`](../html/annotated.html)
- Jerarquía: [`../html/hierarchy.html`](../html/hierarchy.html)
- Lista de archivos: [`../html/files.html`](../html/files.html)
- Diagrama de clases: [`DIAG_CLASES.dia`](DIAG_CLASES.dia)

## Modernización recomendada

Antes de retomar el proyecto conviene:

1. Validar la estimación completa con un conjunto de datos real.
2. Revisar las derivadas históricas de proyección con distorsión tangencial:
   no coinciden exactamente con diferencias finitas.
3. Seleccionar una única rama de estimación: Kalman o filtro de partículas.
4. Modernizar las APIs C de OpenCV que todavía se utilizan.
5. Mover rutas absolutas a argumentos o a un archivo de configuración.
6. Ampliar las pruebas de actualización y seguimiento.
