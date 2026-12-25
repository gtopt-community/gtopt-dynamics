model SEXS_Z "OpenIPSL Controls.PSSE.ES.SEXS, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.SEXS(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end SEXS_Z;
