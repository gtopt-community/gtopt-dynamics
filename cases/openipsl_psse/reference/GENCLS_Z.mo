model GENCLS_Z "OpenIPSL Machines.PSSE.GENCLS, load at constant impedance"
  extends OpenIPSL.Tests.Machines.PSSE.GENCLS(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GENCLS_Z;
