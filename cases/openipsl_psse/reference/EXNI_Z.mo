model EXNI_Z "OpenIPSL Controls.PSSE.ES.EXNI, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.EXNI(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end EXNI_Z;
