model GENSAE_Z "OpenIPSL Machines.PSSE.GENSAE, load at constant impedance"
  extends OpenIPSL.Tests.Machines.PSSE.GENSAE(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end GENSAE_Z;
