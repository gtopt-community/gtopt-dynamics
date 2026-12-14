[English](README.md) | Español

# Kundur dos áreas con EDAC

Red y dinámica de `../kundur_k2a` (TOPS `k2a_val.py`, Kundur 1994,
ejemplo 12.6), sin la falla: a t = 1.0 s se desconecta G1 (700 MW de
2 819 MW).  Sin desprendimiento la frecuencia baja a un nadir de
49.19 Hz en B9 y se asienta en 49.38 Hz (estatismo de 5 % de G2–G4).

`edac.json` es una biblioteca de protecciones (`ProtectionLibrary`,
docs/protections.md) que el `k2a_edac.dyn.json` incluye con
`protection_files` (una definición por uid).  Contiene medidores de
frecuencia en B7 y B9 y una tabla EDAC por carga con la estructura de
la tabla del CEN (escalones de frecuencia absoluta y un escalón de
gradiente supervisado): 49.3, 49.1 y 48.9 Hz, y f < 49.5 Hz con
df/dt < −0.6 Hz/s; 5 % de la carga inicial cada uno, retardo 0.1 s,
interruptor 0.08 s.  Los umbrales están corridos hacia arriba respecto
del EDAC chileno (48.9–48.3 Hz) para que actúen con la pérdida de G1 en
este sistema pequeño.

Resultado (BDF, rtol por defecto): actúan el escalón de gradiente de L1
(1.54 s, 48.35 MW) y el escalón 1 de L1 y L2 (2.97 s y 3.18 s, 136.7 MW);
nadir en B9 49.29 Hz, frecuencia final 49.54 Hz.  El salto de ángulo en
B7 al desconectar G1 produce un pico de la frecuencia medida bajo todos
los umbrales durante unos 13 ms; el retardo de 0.1 s lo filtra (los
escalones arrancan y se reponen sin disparar).

```bash
gtopt_dyn --case ../kundur_k2a/k2a.json --dyn k2a_edac.dyn.json \
  --t-end 20 --out traj.csv --protection-out salida --t-event 1.0
```
