model GENTPJ_Z "OpenIPSL Machines.PSSE.GENTPJ, load at constant impedance"
  extends OpenIPSL.Tests.Machines.PSSE.GENTPJ(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GENTPJ_Z;
