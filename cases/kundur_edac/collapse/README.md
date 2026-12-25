# Kundur dos áreas: quiebre PQBRAK y colapso de tensión

Gemelos del sistema de Kundur (`../../kundur_k2a/k2a.json`,
`../k2a_edac.dyn.json`) con cargas ZIP de potencia activa constante
(`pp = 1`), que bajo `vlow` = 0.7 p.u. pasan a impedancia constante
(PQBRAK de PSS/E).  G3 es la barra libre.  "G2 fuera": G2 con 0 MW, su
barra PQ y un `generator_trip` en t = 0.  Las pruebas están en
`test/source/test_engine_collapse.cpp`.

| caso | red | dinámica | qué pasa |
|------|-----|----------|----------|
| (a) | `k2a_l07_g2out.json`: cargas x0.7, G1 = 450, G4 = 750 MW, G2 fuera | `g1trip_g2out_zip_pq_qz.dyn.json`: G1 dispara en 1 s, Q impedancia constante, sin EDAC | V9 sube por 0.7 en t = 5.3175 s; la proyección de la salida en 5.33 s parte en V9 = 0.700004 y su Newton simplificado oscila a través del quiebre. Punto con solución: la corrida debe llegar al final. |
| (b) | `k2a_l05_g2out.json`: cargas x0.5, G1 = G4 = 350 MW, G2 fuera | `g1trip_g2out_zip_pq_qz_edac.dyn.json`: igual, con EDAC (`../edac.json`) | la etapa 1 desconecta 5 % de L1 y L2 en 4.0338 s; con V7 = 0.677 la rama de impedancia tiene su raíz en V7 = 0.714 y la de potencia en 0.677: ninguna en su lado. Colapso de tensión en la reinicialización. |
| (c) | `k2a_l07.json`: cargas x0.7, G1 = G2 = 450, G4 = 750 MW | `g4trip_zip_pq_qp_edac.dyn.json`: G4 dispara en 1 s, P y Q potencia constante, con EDAC | V9 llega a 0.7 en 4.20076 s y la rama de potencia constante de L2 no tiene solución ahí: el paso cae bajo h_min. Colapso de tensión, diagnosticado por la sonda tras la falla del paso. |

```bash
gtopt_dyn --case k2a_l07_g2out.json --dyn g1trip_g2out_zip_pq_qz.dyn.json \
  --t-end 6 --out traj.csv
gtopt_dyn --case k2a_l05_g2out.json \
  --dyn g1trip_g2out_zip_pq_qz_edac.dyn.json --t-end 6 --out traj.csv
gtopt_dyn --case k2a_l07.json --dyn g4trip_zip_pq_qp_edac.dyn.json \
  --t-end 6 --out traj.csv
```

## Con la transición suave (`pq_break: "smooth"`)

`g1trip_g2out_zip_pq_qz_edac_smooth.dyn.json` y
`g4trip_zip_pq_qp_edac_smooth.dyn.json` son (b) y (c) con la curva C¹ de
PQBRAK (docs/dyn-json.md, "Carga ZIP") en lugar del cambio brusco a
impedancia constante.  Si el colapso desaparece, era un artefacto del
quiebre del modelo de carga; si sigue, es físico.  La prueba
"Kundur twins (b), (c) with pq_break = smooth: outcome" (suite `diag`)
informa el resultado sin afirmarlo.

```bash
gtopt_dyn --case k2a_l05_g2out.json \
  --dyn g1trip_g2out_zip_pq_qz_edac_smooth.dyn.json --t-end 6 --out traj.csv
gtopt_dyn --case k2a_l07.json --dyn g4trip_zip_pq_qp_edac_smooth.dyn.json \
  --t-end 6 --out traj.csv
```
