[English](README.md) | Español

# IEEE 9 barras (WSCC), modelo clásico

Datos de P. M. Anderson y A. A. Fouad, *Power System Control and
Stability*, 2.ª ed., IEEE Press/Wiley, 2003, ejemplo 2.6 (también en
Sauer & Pai, *Power System Dynamics and Stability*, 1998).  Máquinas
GENCLS (forma de potencia del swing, D = 0), cargas de impedancia
constante.  Evento: falla trifásica en B7 en t = 1 s (g = 1e4 p.u.),
despejada en t = 1.083 s abriendo la línea 5-7.

No hay trayectorias publicadas en formato abierto: la referencia es un
integrador independiente (reducción de Kron a los nodos internos + RK4
de paso 1e-4 s) en `test/source/test_validation.cpp`.
