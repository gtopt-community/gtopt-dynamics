[Español](README.es.md) | English

# Red eléctrica de Bangladesh, circa 1995 (caso de carga máxima) — PSS/E RAW + DYR

> **Generado por un convertidor retirado.**  `tools/psse2gtopt` se
> eliminó: leía mal varios campos de PSS/E (cargas de corriente y de
> admitancia constante, CZ / CW / CM, shunts de extremo de línea, J
> negativo, identificador de máquina).  Use `psse2gtopt --dyr` de gtopt.
> Los archivos RAW y DYR no están en este repositorio, así que el caso no
> se regeneró.  Los
> valores guardados no muestran rastro de esos errores: con los voltajes
> impresos en el RAW cada barra cuadra dentro de 0,12 MVA (resolución de
> impresión; en las barras de generación solo se puede revisar P), no se
> omitió ninguna rama ni registro, cada barra tiene a lo más una unidad y
> no hay shunts ni unidades de 3 devanados.  Sin el RAW no se puede
> revisar la demanda reactiva en las barras de generación.

Generado por `psse2gtopt` (`tools/psse2gtopt/`, ya eliminado) desde el
dataset IEEE DataPort "Synthetic Data of Bangladesh Power Grid (Circa
1995) for Dynamic Studies", Abu Zahid (ORCID 0009-0004-1190-8732), 2026,
<https://dx.doi.org/10.21227/kdr1-6d12>, licencia CC BY 4.0.  Los
archivos `bangladesh_1995_NB.net.json` y `bangladesh_1995_NB.dyn.json`
derivan de `bd_power_grid_1995_NB_dyn.raw` (PSS/E v33) y
`bd_power_grid_1995.dyr` del dataset y permanecen bajo CC BY 4.0.  Cite
el dataset (DOI arriba) al usar este caso.

```bash
# para regenerarlo, con el convertidor de gtopt (cambian nombres y uids)
psse2gtopt bd_power_grid_1995_NB_dyn.raw \
    --dyr bd_power_grid_1995.dyr --name bangladesh_1995_NB -o OUTDIR
```

(La variante de carga mínima `bd_power_grid_1995_NM_dyn.raw` se
regenera igual, `--name bangladesh_1995_NM`.)

## Sistema

50 Hz, base 100 MVA.  103 barras, 80 líneas, 34 transformadores de dos
devanados, 27 unidades generadoras, ~1971 MW de carga.  La barra 41 es
la swing y representa la interconexión con India; en dinámica es la
barra infinita de PSS/E (GENCLS con H = 0, escrito con
`infinite_inertia: true`, la FEM constante detrás de ZSORCE, ZX = 0.001
p.u. sobre 1000 MVA).  Máquinas según el `.dyr`: 24 GENROU, 2 GENSAL
(barras 110 y 111, polos salientes), sin excitatrices, gobernadores ni
PSS.  El P/Q de la unidad slack salen del registro RAW; el P de cada
unidad es su programa RAW.

## Cómo correrlo

```bash
gtopt_dyn --case bangladesh_1995_NB.net.json \
          --dyn bangladesh_1995_NB.dyn.json --lf-q-limits 1 ...
```

**Hay que hacer cumplir los límites de Q** (`--lf-q-limits 1`, por
omisión apagado): PSS/E resolvió el caso fuente con límites de Q
aplicados, y la columna QG del RAW es un placeholder en cero,
inconsistente con sus propios voltajes (en la solución impresa las
unidades bajo 1 p.u. están exactamente sobre su QT).  Sin enforcement
el flujo de carga converge a otra solución (de alto Q).  Los warnings
q_limits del `--check` de unidades "outside their range" son las
unidades saturadas exactamente en QT (reporte de borde).

## Validación (este repo)

`test/source/test_psse2gtopt_e2e.cpp`: con enforcement de límites el
flujo de carga convergido reproduce la solución impresa del RAW — error
máx |dV| = 4.9e-6 p.u. y máx |dangle| = 5e-5 grados (la propia
resolución de impresión del RAW, `Vm` a 5 decimales y `Va` a 4), 0 de
103 barras sobre la tolerancia documentada 1e-3; la corrida plana de 10
s mantiene el equilibrio (deriva < 1e-12, residual de inicialización <
1e-12).

## Prueba de referencia del dataset

Según el README del dataset, una falla en la barra 140 aplicada a los
0.12 s y liberada a los 0.24 s mantiene ambos casos de carga estables.
Con una superposición `*.dyn.json` que lleve

```json
"event_array": [
  {"uid": 1, "name": "fault",  "time": 0.12, "type": "bus_fault", "bus": 140},
  {"uid": 2, "name": "clear",  "time": 0.24, "type": "clear_fault", "bus": 140}
]
```

`gtopt_dyn --dyn bangladesh_1995_NB.dyn.json --dyn overlay.dyn.json
--lf-q-limits 1` reproduce esa prueba.  El dataset no publica
trayectorias; el modelo no ha sido validado contra eventos registrados.

## Cobertura del importador

El `tools/psse2gtopt` retirado leía: BUS (IDE 4 se descarta con
entrada de reparación), LOAD (P/Q constantes; las partes ZIP se pliegan
en el voltaje solucionado, con nota), GENERATOR (MBASE/ZR/ZX alimentan
los registros de máquina), BRANCH, TRANSFORMER (2 y 3 devanados; taps
fijos; el dataset trae CW 1, CZ 1, sin LTC), FIXED/SWITCHED SHUNT
(susceptancia inicial).  No convertido (listado en el reporte de
conversión): control LTC de transformadores, control escalonado de
shunts, datos de transformador de planta (RT/XT/GTAP), regulación
remota (IREG), líneas DC, FACTS, máquinas de inducción, secciones de
metadata.  dyr: GENCLS/GENROU/GENSAL (y GENROE/GENSAE) mapean 1:1 a los
arreglos de máquina; TGOV1, IEEET1, SEXS, PSS2A a sus arreglos de
controlador; cualquier otro nombre de modelo cae en `unmapped_array`.
