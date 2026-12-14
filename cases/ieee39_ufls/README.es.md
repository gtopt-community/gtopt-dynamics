[English](README.md) | Español

# IEEE 39 barras con EDAC por escalones (UFLS)

Estudio de la etapa M5 de protecciones (docs/protections.md §8).

- Red y máquinas: `../pf2gtopt_ieee39` (GENCLS; ver su README).
- `ieee39_ufls.dyn.json`: las máquinas de ese caso más un TGOV1 por
  unidad (estatismo 5 % sobre la potencia nominal, sin reserva rodante),
  el disparo de G 09 (barra 38, 830 MW) a t = 1 s y la biblioteca
  `ufls.json`.
- `ufls.json` (`ProtectionLibrary`): el esquema convencional por
  escalones de C. Li et al., IEEE Trans. PWRS 35(2), 2020,
  doi:10.1109/TPWRS.2019.2943150, Sec. V-A, Tabla I.  Son cuatro
  escalones (59,5 / 59,3 / 59,1 / 58,9 Hz, 7 % de la carga, 0,3 s) más
  el escalón lento (2,5 % a 59,5 Hz, 10 s), en cada una de las 19
  cargas.
- `ieee39_ufls_hli.dyn.json`: el mismo caso con todos los H × 0,3324.
  Iguala la pendiente inicial de la Fig. 12 de Li et al.; es una
  calibración declarada.
- `li2020/`: digitalización de esa figura (`digitize_fig12.py`,
  `fig12_830mw_stage.csv`) y comparación (`compare.py`,
  `comparison.csv`).
- `make_case.py` regenera los archivos `.json`.

```bash
gtopt_dyn --case ../pf2gtopt_ieee39/IEEE_39.net.json \
  --dyn ieee39_ufls.dyn.json --t-end 60 --out traj.csv \
  --protection-out salida --t-event 1.0
```

Resultado (H de Athay): se desprenden 1 006 MW (escalones 1, 2 y 5 en
las 19 cargas).  El nadir COI es 59,24 Hz a los 11,6 s y la frecuencia
es 60,00 Hz a los 60 s.  Sin el EDAC la frecuencia sigue cayendo
(55,5 Hz a los 60 s).  Con H × 0,3324 el nadir es 59,17 Hz a los
2,53 s; Li et al. dan 59,16 Hz a los 2,06 s (docs/protections.md §8).
