[English](README.md) | Español

# IEEE 14 barras con un motor de inducción de doble jaula (referencia ANDES)

Caso de validación de `cim5_array` contra
[ANDES](https://github.com/CURENT/andes) 2.0.0 (GPL-3.0; H. Cui, F. Li,
K. Tomsovic, IEEE Trans. Power Systems 36(2), 2021,
doi:10.1109/TPWRS.2020.3017019), modelo `Motor5` (motor de doble jaula
de PSAT, F. Milano, *Power System Modelling and Scripting*, Springer
2010, cap. 15).

- Red, máquinas y cargas: las del caso `andes_ieee14_fload` sin las
  cargas exponenciales (GENROU con Efd y Pm constantes, `swing:
  "power"`; cargas PQ de impedancia constante).
- Motor en la barra 4: Sn = 30 MVA, rs 0.01, xs 0.1, rr1 0.01, xr1 0.15,
  rr2 0.05, xr2 0.06, xm 3, Hm 0.5 s; par c1 = 0.15, c2 = c3 = 0.075 en
  la base del sistema (ANDES usa c2·s² en lugar de c3·s²: con c2 = c3 da
  el polinomio en ω).  En ANDES el motor entra al flujo de carga; su P, Q
  (30.147 MW, 17.944 Mvar) es aquí la demanda `m4`, y gtopt-dynamics
  encuentra el mismo deslizamiento (0.011762) sin shunt de compensación.
- Evento: falla x = 0.1 p.u. en la barra 4 desde 1.0 s, despejada a
  1.1 s (el motor se recupera) o a 1.4 s (se frena: s ≈ 0.28 y |V4| ≈
  0.54; ANDES detiene la simulación a 1.576 s por su criterio de
  separación angular).

Reproducir (ANDES 2.0.0; `Runtime.sparselib=spsolve`: KLU de ANDES falla
en el flujo de carga con el motor):

```bash
cd reference
python run_andes_motor.py 1.1 andes_motor_1.1.csv   # + ieee14.raw de ANDES
python run_andes_motor.py 1.4 andes_motor_1.4.csv
```

`reference/andes_motor5_fault_b4_clear{1.1,1.4}.csv`: t, |V4|,
deslizamiento, P, Q y Te del motor (base del sistema), velocidad del
GENROU 1, cada 4 ms.
