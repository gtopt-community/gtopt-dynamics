model ESAC2A_Z "OpenIPSL Controls.PSSE.ES.ESAC2A, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESAC2A(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESAC2A_Z;
