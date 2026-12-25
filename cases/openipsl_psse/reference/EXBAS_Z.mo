model EXBAS_Z "OpenIPSL Controls.PSSE.ES.EXBAS, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.EXBAS(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end EXBAS_Z;
