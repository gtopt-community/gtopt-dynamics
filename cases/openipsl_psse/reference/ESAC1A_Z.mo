model ESAC1A_Z "OpenIPSL Controls.PSSE.ES.ESAC1A, load at constant impedance"
  extends OpenIPSL.Tests.Controls.PSSE.ES.ESAC1A(
    constantLoad(a = Complex(0, 0), b = Complex(1, 1)));
end ESAC1A_Z;
