model GGOV1DU_Z "OpenIPSL Controls.PSSE.TG.GGOV1DU, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.TG.GGOV1DU(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GGOV1DU_Z;
