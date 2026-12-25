model EXST1_Z "OpenIPSL Controls.PSSE.ES.EXST1, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.EXST1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end EXST1_Z;
