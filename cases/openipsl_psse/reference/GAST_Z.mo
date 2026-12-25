model GAST_Z "OpenIPSL Controls.PSSE.TG.GAST, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.GAST(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GAST_Z;
