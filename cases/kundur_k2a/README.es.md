[English](README.md) | Español

# Kundur dos áreas (versión de validación de TOPS)

Datos de `tops/ps_models/k2a_val.py` de
[TOPS](https://github.com/hallvar-h/TOPS) (MIT, commit 41d913dff6),
que reproduce el modelo PowerFactory de `powerfactory_model.pfd`:

- S_base = 900 MVA, 50 Hz, barra slack B3;
- líneas de 230 kV en p.u. por km sobre la base de 900 MVA;
- G1–G4 con el modelo de sexto orden (X''q = X''d, sin saturación,
  D = 0) y la forma de par del swing;
- controles SEXS, TGOV1 y STAB1 iguales en las cuatro máquinas;
- cargas de impedancia constante y condensadores de admitancia
  constante.

Evento: falla franca (1e6 p.u.) en B1 entre 1.0 y 1.1 s. La referencia
PowerFactory está en `reference/`.

Origen: P. Kundur, *Power System Stability and Control*, McGraw-Hill,
1994, ejemplo 12.6.
