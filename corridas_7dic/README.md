# Corridas del 7 de diciembre de 2026 · capytown_G3

Datos crudos de todas las corridas del último día de laboratorio: un bag y dos CSV por corrida, tal como los grabó el carro.

> La fecha de los archivos dice «Nov 2–3» porque el reloj del carro estaba atrasado; son las corridas del 7/12.

## Qué hay en cada carpeta

| Carpeta | Contenido |
| --- | --- |
| `csv/<corrida>.csv` | Registro del ejecutor cada 33 ms: estado, pose creída (x, y, th), v, w |
| `csv/<corrida>_pits.csv` | Una fila por parada: vuelta, estación, llegada (s), tiempo del pit (s), error antes y después del acople (cm y °), reintentos, escalas cd y ca, error de la odometría (cm) |
| `bags/<corrida>.tar.gz` | Bag de ROS 2 (/odom, /imu, /cmd_vel, /tag/pose), comprimido por corrida |

Para abrir un bag: `tar xzf bags/tanda_4v_5.tar.gz` y después `ros2 bag info tanda_4v_5`.

- `tanda_4v_5` y `e4_e1_e2_2` no tienen `metadata.yaml` (el carro se apagó o se cortó la grabación). Se regenera con `ros2 bag reindex <carpeta>`.
- El bag de `e4_e1_e2_2` quedó dañado; sus CSV están completos.

## Corridas

| Corridas | Qué se probó | Comando del ejecutor |
| --- | --- | --- |
| linea_e2_1 … linea_e2_6 | Tramo E1 → E2 con el brazo de E2. Las 1–4 con la referencia vieja del tag y con dos bringup corriendo (odometría duplicada); la 5 y la 6 ya corregidas | `modo:=tramo destino:=2` |
| linea_e1_1 | Tramo E4 → E1 con el brazo de E1 (carga) | `modo:=tramo destino:=1` |
| e4_e1_e2_1 … e4_e1_e2_4 | Tramos encadenados E4 → E1 → E2 con los brazos de E1 y E2 | `modo:=tramo destino:=1 tramos:=2` |
| e3_e4_1 … e3_e4_5 | Tramo E3 → E4 con el brazo de E4 (descarga); desde la 5 con acople de 1,5 cm | `modo:=tramo destino:=4` |
| e3_e2_1, e3_e2_2 | Tramos encadenados E3 → E4 → E1 → E2 | `modo:=tramo destino:=4 tramos:=3` |
| e2_e3_1, e2_e3_2 | Tramo E2 → E3 con el brazo de E3 | `modo:=tramo destino:=3` |
| tanda_4v_1 … tanda_4v_5 | Tanda de 4 vueltas con los 4 brazos | `modo:=cuadrado vueltas:=4 tol_pos:=0.015` |

## Tanda más larga: tanda_4v_5

Dos vueltas completas y parte de la tercera, con los 4 brazos. En los 10 pits con medición el error bajó después del acople.

| Vuelta | Estación | Llegada (s) | Error antes (cm) | Error después (cm) | Reintentos | Pit (s) |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | E1 (carga inicial) | 2,0 | — | — | 0 | 3,7 |
| 1 | E2 | 27,0 | 4,3 | 1,4 | 1 | 25,1 |
| 1 | E3 | 77,9 | 18,5 | 4,2 | 2 | 24,8 |
| 1 | E4 | 129,1 | 6,3 | 1,5 | 2 | 28,7 |
| 1 | E1 | 183,7 | 13,3 | 1,1 | 1 | 18,6 |
| 2 | E2 | 228,0 | 13,6 | 1,6 | 2 | 34,2 |
| 2 | E3 | 289,3 | 3,8 | 2,7 | 2 | 29,0 |
| 2 | E4 | 344,3 | 8,2 | 0,9 | 2 | 26,8 |
| 2 | E1 | 396,8 | 12,6 | 0,7 | 1 | 17,2 |
| 3 | E2 | 440,8 | 8,4 | 0,6 | 1 | 27,8 |
| 3 | E3 | 497,9 | 9,3 | 0,7 | 1 | 22,0 |

Vuelta 1: 202 s (de la salida a dejar E1). Vuelta 2: 212 s. Las escalas se mantuvieron estables: cd entre 0,998 y 1,016; ca entre 1,028 y 1,031.

Configuración de las referencias (`ref_tags`, dist cm · lat cm · giro °): E1 27,3 · −3,8 · 3,5 · E2 30,7 · 2,5 · −0,1 · E3 26,6 · 0,1 · 1,0 · E4 30,9 · 0,5 · −0,6.
