model SCRX_Z "OpenIPSL Controls.PSSE.ES.SCRX, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.SCRX(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end SCRX_Z;
