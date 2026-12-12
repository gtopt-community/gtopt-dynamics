# Smooth-disturbance checks of the ESAC7B comparison

Two OpenModelica models that separate the fault switching from the
model (README, "Where the gap comes from").  Run them like
`run_openmodelica.sh` (OpenModelica 1.27.1, OpenIPSL, tolerance 1e-9).

Voltage reference step, no fault: a copy of
`OpenIPSL.Tests.Controls.PSSE.ES.AC7B` with

    extends OpenIPSL.Tests.BaseClasses.SMIB(pwFault(t1=100, t2=100.15),
      constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
    Modelica.Blocks.Sources.Step const(height=0.01, startTime=1)

(`const` feeds VOTHSG and VUEL, so the step is 0.02 p.u.; classes
referenced as `OpenIPSL.Electrical...`).  gtopt-dynamics: the case's
dyn.json plus

    {"uid": 1, "name": "vref_step", "time": 1.0,
     "type": "reference_change", "generator": 1, "ref": "vref",
     "value": 0.02, "mode": "delta"}

and no fault events.

Fault with KDR = 0:

    model AC7B_nokd
      extends OpenIPSL.Tests.Controls.PSSE.ES.AC7B(
        constantLoad(a = Complex(0, 0), b = Complex(1, 1)),
        aC7B(K_DR = 0));
    end AC7B_nokd;

gtopt-dynamics: `kdr: 0` in `esac7b_array`.
