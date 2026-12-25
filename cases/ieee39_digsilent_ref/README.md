# IEEE 39 barras según el informe de DIgSILENT

El sistema New England de 39 barras con los datos y los modelos que
especifica el informe de PowerFactory, y la reproducción de sus seis
casos de estabilidad transitoria (Sec. 3.2.1).

**Alcance de la validación: solo AVR.**  Faltan los gobernadores: el
informe no publica los parámetros de los IEEEG1 de G 02 - G 09 ni del
IEEEG3 de G 10 (gtopt-dynamics tiene ambos modelos).  Además, G 05 (dos
máquinas de 300 MVA en PowerFactory) se modela como una sola máquina de
600 MVA.

## Fuente

DIgSILENT GmbH, *39 Bus New England System*, descripción del modelo de
PowerFactory, Rev.2.  El informe es de DIgSILENT GmbH y no se copia
aquí: ni el PDF, ni sus figuras, ni un archivo de PowerFactory.  Aquí
sólo están los números de sus tablas, escritos en `make_case.py`, y
los archivos que ese script genera.  Los datos de
red del informe son los de Athay, Podmore y Virmani, IEEE Trans. PAS-98(2),
1979.

`make_case.py` transcribe las tablas del informe.  No lee el DGS de
VeraGrid, que difiere del informe: la reactancia del Trf 20 - 34 está
duplicada (no tiene `ntnum`), la carga capacitiva de la línea 25 - 26 es
distinta y los taps de 11 - 12 y 13 - 12 están en el otro devanado.  Ver
`../pf2gtopt_ieee39/README.md`.

## Ficheros

| Fichero | Contenido |
|---------|-----------|
| `ieee39_digsilent_ref.net.json` | Red: Tablas 1 (cargas), 2 (despacho), 3 (líneas) y 5 (transformadores con tap), en p.u. sobre 100 MVA, con el tap en `bus_a`.  G 02 (barra 31) es la referencia. |
| `ieee39_digsilent_ref.dyn.json` | Máquinas, AVR y cargas tal como las define el informe. |
| `ieee39_digsilent_ref_genrou.dyn.json` | La misma, con GENROU en vez del modelo de sexto orden en G 01 - G 09.  Sirve para comprobar si la elección del modelo de máquina influye. |
| `studies/*.json` | Los seis casos de la Sec. 3.2.1 como side-cars de eventos (falla en t = 1 s). |
| `cct.py` | Búsqueda del tiempo crítico de despeje (CCT) y veredicto en los tiempos del informe. |
| `cct_results.csv` | Resultado de `cct.py` sobre los dos side-cars **sin `vhigh`**.  Es el resultado de validación publicado aquí. |
| `cct_results_vhigh.csv` | (lo genera `cct.py`; no está incluido) El mismo cálculo con `vhigh` = 1,2.  Ver "Corrida con `vhigh`". |
| `cct_results_typical_ieeeg1.csv` | **Sensibilidad etiquetada, no es resultado de validación**: IEEEG1 con valores típicos, no los del informe (ver abajo).  Corrida sin `vhigh`. |

## Modelos

| Informe | gtopt-dynamics |
|---------|-----------------|
| G 01 - G 09, modelo estándar de PowerFactory (Tabla 8, base de máquina, x''d = x''q, Ra = 0, sin datos de saturación) | `sixth_array`: el modelo de sexto orden de Anderson-Fouad / PowerFactory (como `GEN` de TOPS), con ecuación de oscilación `torque` como en PowerFactory.  En el side-car `_genrou`, GENROU con `xl` y sin saturación. |
| G 10, polos salientes (Tabla 8, sin T'q0) | `gensal_array` |
| G 05: en PowerFactory son dos máquinas de 300 MVA en paralelo (Tabla 8 lista una; transformador 2 x 300 MVA en la Tabla 6; `ngnum` = 2 a 254 MW cada una en el DGS; H = 26,0 s sobre 100 MVA en la Tabla 7, que equivale a 4,333 s sobre 600 MVA) | Una máquina equivalente de 600 MVA con los mismos valores en p.u. |
| AVR IEEE T1 en G 02 - G 10 (Tabla 9); G 01 sin AVR | `ieeet1_array`, Tr = 0.  La saturación SE(Efd) = A·exp(B·Efd) pasa por (E1, Se1) y (E2, Se2): `sat_a`, `sat_b`.  G 01 tiene excitación constante. |
| Carga P ∝ U¹, Q ∝ U² entre 0,8 y 1,2 p.u.; impedancia constante fuera (Sec. 2.2.1) | `exp_load_array` con np = 1, nq = 2, vlow = 0,8 y vhigh = 1,2: impedancia constante por debajo de 0,8 p.u. y por encima de 1,2 p.u.  Un binario sin `vhigh` no lo aplica, y `cct.py` rechaza ese binario. |
| Gobernadores IEEE G1 (G 02 - G 09) e IEEE G3 (G 10) | **No modelados.**  El informe da solo el tipo, sin parámetros.  Quedan listados en `unmapped_array`; `cct.py --typical-ieeeg1 --typical-ieeeg3` los agrega con valores típicos (sensibilidad). |
| PSS (desactivados en el informe) | Ninguno. |

## Validación del flujo de potencia

Se compara con las Tablas 10 y 11 del informe.  La simulación plana de
10 s parte de este flujo de potencia.

- Tensiones: error máximo de módulo 4,9e-5 p.u. y de ángulo 0,005°.
- Generación de G 02 (barra de referencia): 520,81 MW, igual que el
  informe.
- Q de las diez unidades: igual a la del informe en ±0,01 Mvar.
- Deriva máxima de la simulación plana de 10 s: 7,7e-12.

## Tiempos críticos de despeje

Las fallas son trifásicas francas en t = 1 s.  En el caso de la línea, la
falla está al comienzo de la Line 02 - 03 (barra 02) y se despeja abriendo
la línea.  Se considera inestable un caso si el ángulo de alguna máquina se
aleja más de 180° del centro de inercia (ponderado por H·S) en 10 s.  La
bisección tiene paso de 5 ms.  Las corridas de esta tabla usan BDF y las tolerancias por omisión, y son
**sin `vhigh`**: se hicieron antes de que el modelo lo tuviera.  Es una validación solo de AVR,
sin gobernadores.

| Falla | Informe estable / inestable [ms] | `sixth` [ms] | `genrou` [ms] | ¿Dentro? | Máquina que pierde sincronismo |
|-------|-----------------------------------|--------------|---------------|----------|--------------------------------|
| Bus 16 | 180 / 200 | 165 - 170 | 165 - 170 | no (−15 ms) | G 09 / G 03 |
| Bus 31 | 210 / 230 | 215 - 220 | 215 - 220 | **sí** | G 02 (como el informe) |
| Line 02 - 03 | 230 / 250 | 220 - 225 | 225 - 230 | no (−5 a −10 ms) | G 09 (como el informe) |

El caso Bus 31 queda dentro del intervalo del informe, con la máquina que
el informe indica.  En Line 02 - 03 la máquina que pierde sincronismo
también coincide (G 09), pero el CCT queda entre 5 y 10 ms por debajo.
Bus 16 queda 15 ms por debajo.  Los dos modelos de máquina difieren en a lo
más 5 ms, así que la elección del modelo no explica los fallos.

### Por qué fallan Bus 16 y Line 02 - 03: diferencias de datos

1. **Faltan los gobernadores.**  El informe usa IEEEG1 e IEEEG3 sin dar
   sus parámetros.  Como
   **sensibilidad etiquetada, nunca como resultado de validación**,
   `cct.py --typical-ieeeg1` agrega
   IEEEG1 con valores típicos a G 02 - G 09 (K = 20, T3 = 0,1 s, T4 =
   0,3 s, T5 = 7 s, T6 = 0,6 s, K1/K3/K5 = 0,3/0,4/0,3; Kundur 1994).
   Esos valores **no son los del informe**.  Con ellos (y sin `vhigh`)
   los tres CCT
   suben 5 a 20 ms (`cct_results_typical_ieeeg1.csv`):

   | Falla | `sixth` + IEEEG1 [ms] | `genrou` + IEEEG1 [ms] |
   |-------|-----------------------|------------------------|
   | Bus 16 | 175 - 180 | 180 - 185 (dentro) |
   | Bus 31 | 220 - 225 (dentro) | 220 - 225 (dentro) |
   | Line 02 - 03 | 237,5 - 242,5 (dentro) | 242,5 - 247,5 (dentro) |

   Así, la falta de gobernador basta para explicar la diferencia.  Durante
   la falla, el gobernador reduce la potencia mecánica de las máquinas que
   aceleran.  Mientras el informe no publique los parámetros reales, esto
   no puede cerrarse con más precisión.

2. **Falta el tramo de impedancia constante por encima de 1,2 p.u.**
   Después del despeje, en las corridas estables más cercanas al CCT, la
   tensión de alguna barra con carga supera 1,2 p.u.  En los dos casos
   que fallan sí ocurre:
   - Bus 16 a 165 ms: máximo 1,280 p.u. en la barra 29, durante 0,76 s.
   - Line 02 - 03 a 220 ms: máximo 1,316 p.u. en la barra 29, durante
     1,11 s.

   En Bus 31, el caso que coincide, nunca ocurre (máximo 1,151 p.u.).
   Por encima de 1,2 p.u., el informe consume P ∝ U², más que P ∝ U¹.
   Eso frena a G 09 (barra 38, que está cerca de la barra 29), así que el
   modelo del informe es más estable en esos dos casos.  Ambos efectos van
   en la dirección de las diferencias observadas.  ExpLoad ya
   tiene `vhigh` y el caso lo usa (`vhigh` = 1,2); los CCT con `vhigh`
   no están publicados aquí.

No hay evidencia de un error de gtopt-dynamics:

- El flujo de potencia coincide con el informe a 5e-5 p.u.
- La simulación plana deriva 7,7e-12.
- Los dos modelos de máquina coinciden en 5 ms.
- En el caso sin tensiones altas (Bus 31), el resultado cae dentro del
  intervalo del informe con la máquina correcta.

## Modelos y datos que faltan en la comparación

- **IEEEG3**, el gobernador hidráulico de G 10: el modelo
  existe (`ieeeg3_array`), pero el informe no da
  sus parámetros.  `cct.py --typical-ieeeg3` agrega a G 10 un IEEEG3
  típico (`TYPICAL_IEEEG3`: servo TG 0,05 s, TP 0,04 s, ±0,1 p.u./s,
  σ 0,05, δ 0,3, TR 5 s, TW 1 s, turbina ideal del informe IEEE de 1973):
  la misma clase de sensibilidad etiquetada que los IEEEG1 típicos.
- **`vhigh` en ExpLoad**: impedancia constante por encima de 1,2 p.u.
  El modelo lo tiene; los resultados de arriba son anteriores.
- No faltan modelos para los parámetros de IEEEG1, sino datos: el informe
  no los publica.

## Corrida con `vhigh`

Con un `gtopt_dyn` que tenga `vhigh` en ExpLoad, este comando recalcula
los tres CCT con ambos side-cars y escribe `cct_results_vhigh.csv`:

```bash
python3 cct.py --bin <build>/standalone/gtopt_dyn --out <dir>
```

El script corre a lo más dos `gtopt_dyn` a la vez.  Antes de correr,
consulta `--dump-schema` del binario y se niega si ExpLoad no tiene
`vhigh`.  Un binario anterior ignoraría el campo y repetiría
`cct_results.csv` sin decirlo.

Cada corrida escribe además su `--report`.  El script imprime y registra
los cruces de la raíz `vhigh` (`root_events`, modelo `exp_load`, raíz 1,
sumados sobre las cargas) y sus duplicados (re-cruces dentro de la
ventana de duplicados, es decir, castañeteo).  A su lado registra los de
`vlow` (raíz 0).  Las columnas de `cct_results_vhigh.csv` son:

- `vhigh_hits_cct_stable` y `vhigh_duplicates_cct_stable`: corrida en
  el último despeje estable.
- `vhigh_hits_cct_unstable` y `vhigh_duplicates_cct_unstable`: corrida
  en el primer despeje inestable.
- `vhigh_hits_max_any_run`: máximo sobre todas las corridas.
- `vlow_hits_cct_stable` y `vlow_duplicates_cct_stable`.

Sin `vhigh`, Line 02 - 03 a 220 ms da 46
cruces de `vlow` con 10 duplicados.

## Regenerar

```bash
python3 make_case.py      # red, side-cars y studies/
python3 cct.py --bin <build>/standalone/gtopt_dyn --out <dir>   # -> cct_results_vhigh.csv
# sensibilidad etiquetada (IEEEG1 típicos, no del informe):
python3 cct.py --bin <build>/standalone/gtopt_dyn --out <dir> \
    --typical-ieeeg1 --csv cct_results_typical_ieeeg1.csv
# lo mismo con el IEEEG3 típico en G 10:
python3 cct.py --bin <build>/standalone/gtopt_dyn --out <dir> \
    --typical-ieeeg1 --typical-ieeeg3 \
    --csv cct_results_typical_ieeeg1_ieeeg3.csv
```

Para un solo caso del informe:

```bash
gtopt_dyn --case ieee39_digsilent_ref.net.json \
    --dyn ieee39_digsilent_ref.dyn.json \
    --dyn studies/fault_bus31_stable.json --t-end 10 --out out.csv
```
