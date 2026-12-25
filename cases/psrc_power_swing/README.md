# Oscilación de potencia KCL–SEK (IEEE PSRC D6, Apéndice B)

Caso de literatura del bloqueo por oscilación (68/PSB) y del disparo por
pérdida de sincronismo (78/OOS) de gtopt-dynamics
(`power_swing_array`, docs/protections.md §3b).

Fuente: IEEE PSRC WG D6, *Power Swing and Out-of-Step Considerations on
Transmission Lines*, informe del Power System Relaying Committee,
19-07-2005, Apéndice B "PSB and OST sample calculations for an
interconnected system", pp. 49–53,
<https://pes-psrc.org/kb/report/080.pdf> (no se copia
aquí; el caso usa los números del ejemplo).
La fórmula de la impedancia aparente de dos fuentes es su ec. (2)–(5)
(p. 10) y la del temporizador su ec. (9) (p. 22).

## Qué se reproduce

El ejemplo del Apéndice B: cuatro unidades de 147 MVA en KCL envían
570 MW a SEK por dos líneas de 230 kV (2L295 y 2L299).  Una falla
trifásica cerca de KCL en 2L299 se despeja abriendo 2L299; según el
tiempo de despeje la oscilación es estable o no.  El relé en KCL sobre
2L295 usa dos rectángulos concéntricos y un temporizador:

| Ajuste (p.u., 100 MVA / 230 kV) | PSRC | aquí |
|---|---|---|
| RR/LR interior | ±0,02 | `r_inner` 0,02 |
| RR/LR exterior | ±0,05 | `r_outer` 0,05 |
| TX interior / exterior | 0,017 / 0,025 | `x_inner` / `x_outer` |
| BX interior | 0,02 en la tabla (es el fondo: −0,02) | `x_inner_bottom` −0,02 |
| BX exterior | "BX-Inner − 0,02" = −0,04 (la tabla dice −0,02, contradice su propia regla) | `x_outer_bottom` −0,04 |
| temporizador | 2 ciclos | `t_psb` 2/60 s |
| disparo | a la entrada (TOWI) | `oos_trip` `way_in` |
| zona 1 | 0,034∠81,7° | `z1_2L295_KCL` (mho, monitor, bloqueada por el PSB) |

Red (`psrc_kcl_sek.json`): Z-SEK 0,014∠87,4°, Z-línea 0,043∠81,7°
(cada circuito, sin carga capacitiva) y Z-KCL 0,340∠86,3° por unidad,
las cuatro en paralelo (0,085∠86,3°) como la reactancia transitoria de
un GENCLS equivalente (`ra` + j`xdp`).  SEK es una fuente ideal (H = 0)
detrás de Z-SEK.

**Supuesto declarado:** el PSRC no publica la inercia.  Se usa H = 3,0 s
en 147 MVA por unidad (hidráulica típica) = 17,64 s en 100 MVA, D = 0,
forma de oscilación `power`.  Por eso los tiempos absolutos no son los
del PSRC (que usó el modelo completo del sistema); la comparación con el
PSRC es geométrica.

Eventos: falla en KCL a 1,0 s (x = 1e-4 p.u.), despeje y apertura de
2L299 a 1,0 + t_c.  El tiempo crítico de despeje de este modelo es
0,1499 s; `psrc_stable.dyn.json` despeja en 8 ciclos (0,1333 s) y
`psrc_unstable.dyn.json` en 10 ciclos (0,1667 s), un ciclo a cada lado
como en el PSRC ("about one cycle").

## Referencia independiente

`reference/psrc_reference.py` integra el mismo sistema reducido con
scipy (DOP853, rtol 1e-11) a partir de los mismos archivos de datos (no
comparte código con gtopt), ubica los cruces con brentq y escribe
`reference/psrc_reference.json`.  La prueba
`test/source/test_protection_psrc_swing.cpp` corre gtopt y compara.

    python3 -I reference/psrc_reference.py --json reference/psrc_reference.json
    gtopt_dyn --case psrc_kcl_sek.json --dyn psrc_unstable.dyn.json \
      --t-end 1.6 --protection-out out_unstable

## Resultados

Referencia (scipy) y PSRC.  La prueba C++ exige que los tiempos de gtopt
coincidan con la referencia a 0,5 ms:

| Magnitud | Referencia | PSRC App. B |
|---|---|---|
| E' [p.u.], δ0 [°] | 1,1371, 36,77 | | — |
| centro eléctrico post-falla [p.u.] | 0,0007 − 0,0141j | | "(0,00, −0,002)" en los transformadores |
| TCC [s] | 0,1499 | | (no publicado) |
| estable: Z tras el despeje [p.u.] | 0,1150 − 0,0077j | | 0,075 − 0,02j |
| estable: entrada exterior [s] | 1,32514 | | — |
| estable: oscilación detectada (bloqueo) [s] | 1,35848 | | — |
| estable: máximo acercamiento [p.u.] | 0,0481 − 0,0117j | | 0,04 + 0,00j |
| estable: salida exterior (desbloqueo) [s] | 1,42997 | | — |
| estable: δ máximo [°] | 112,65 | | — |
| inestable: Z tras el despeje [p.u.] | 0,0877 − 0,0103j | | 0,063 − 0,014j |
| inestable: oscilación detectada [s] | 1,27444 | | — |
| inestable: entrada interior = disparo TOWI [s] | 1,37389 | | — |
| inestable: recorrido R 0,05 → 0,02 [s] | 0,133 | | ≈ 0,29 |
| inestable: cruce de R = 0 [p.u.] | −0,0095j | | ≈ −0,002j |

Lectura:

- La clasificación coincide con el PSRC: la oscilación estable entra al
  rectángulo exterior, no al interior (gira en R = 0,048 p.u. frente a
  0,04 en el PSRC) y no dispara; la inestable entra al interior después
  del temporizador y dispara a la entrada.
- El lugar de Z cruza el eje X dentro de los transformadores de KCL
  (X < 0), como en el PSRC; aquí 0,0095 p.u. más abajo porque
  |E'|/|V_SEK| = 1,14 desplaza el centro (círculo de k > 1, PSRC Fig. 3b).
- El recorrido 0,05 → 0,02 dura 0,133 s frente a ≈ 0,29 s: depende de
  la inercia (supuesta) y de lo lejos que está t_c del TCC (el PSRC
  simuló el caso inestable casi en el límite).  Con el temporizador de
  2 ciclos (33 ms) ambos son oscilaciones, no fallas.
- La diferencia del punto tras el despeje (0,115 frente a 0,075 p.u. en
  R) es el ángulo al despeje: el PSRC usó máquinas con AVR y el sistema
  completo; con el modelo clásico el ángulo al despeje del caso estable
  es 63,3°.

La prueba también verifica en cada paso que la Z de gtopt es la de la
fórmula de dos fuentes del PSRC (ec. 2) con el ángulo de la máquina
(error relativo < 1e-6).

## OpenIPSL

OpenIPSL no tiene relés de
distancia, PSB ni OOS (`NonElectrical/Logical/Relay*.mo` son
conmutadores lógicos), de modo que no hay caso `openipsl_*` equivalente.
