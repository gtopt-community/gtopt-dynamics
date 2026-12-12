model GGOV1_Z "OpenIPSL GGOV1 SMIB test, constant-impedance load, Teng = 0"
  extends OpenIPSL.Tests.Controls.PSSE.TG.GGOV1(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)),
    gGOV1(Teng = 0));
end GGOV1_Z;
