model URST5T_Z "OpenIPSL Controls.PSSE.ES.URST5T, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.URST5T(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end URST5T_Z;
