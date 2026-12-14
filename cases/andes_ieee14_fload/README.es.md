[English](README.md) | Español

# IEEE 14 barras con cargas exponenciales dependientes de la frecuencia (referencia ANDES)

Caso de validación de `exp_load_array` contra
[ANDES](https://github.com/CURENT/andes) 2.0.0 (GPL-3.0; H. Cui, F. Li,
K. Tomsovic, IEEE Trans. Power Systems 36(2), 2021,
doi:10.1109/TPWRS.2020.3017019), modelo `FLoad` (PSAT / ANDES).

- Red: `andes/cases/ieee14/ieee14.raw` convertida con `psse2gtopt --dyr`;
  consignas de tensión = `VS` del RAW, como ANDES (que no aplica Qmax).
- Máquinas: los cinco GENROU de `ieee14.dyr` (`reference/ieee14_genrou.dyr`),
  sin excitatrices ni gobernadores (Efd y Pm constantes), con
  `swing: "power"`: el GENROU de ANDES resuelve M ω' = τm − τe con τm
  constante y τe = Pe (estator sin la velocidad), que es la forma
  `power` de gtopt-dynamics.  Con la forma `pss_e` (por omisión) la
  velocidad difiere 1.6e-3 p.u. a 5 s porque la frecuencia cae 1.8 %.
- Las 11 cargas: P = P0 (V/V0)^1.3 f^1.5, Q = Q0 (V/V0)^2 f^0.5
  (`frequency_form: "power"`, la forma de ANDES; `vlow` = 0.1 para que
  no conmute, ANDES no tiene ese cambio).
- Frecuencia de barra: gtopt-dynamics usa un washout del ángulo con
  `tf` = 0.02 s; ANDES `BusFreq` es un retardo `Tf` seguido de un washout
  `Tw`; la referencia usa Tf = 1 ms, Tw = 0.02 s (el retardo de 1 ms es
  la única diferencia de modelo).
- Evento: shunt g = 0.3 p.u. (30 MW a 1 p.u.) conectado en la barra 4 a
  1.0 s; sin gobernadores la frecuencia cae y las cargas la amortiguan.

Reproducir (ANDES 2.0.0, con `ieee14.raw` de ANDES):

```bash
cd reference
python run_andes_fload.py andes_fload.csv
```

`reference/andes_fload_shunt_b4.csv`: t, |V| en las barras 2, 4, 9, 14,
f [p.u.] medida en las barras 4 y 14, velocidad de los GENROU 1 y 8,
cada 4 ms.
