model WSIEG1_Z "OpenIPSL Controls.PSSE.TG.WSIEG1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.WSIEG1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end WSIEG1_Z;
