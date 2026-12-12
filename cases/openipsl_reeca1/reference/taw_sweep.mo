package TAW "REECA1 voltage-control tests with the PI anti-windup time constant T_aw = 1e-4 (OpenIPSL default), 1e-5 and 1e-6 s"
  model VoltageQControl_taw1em4
    extends REECA1_Z.REECA1VoltageQControl_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-4), pI_No_Windup_notVariable(T_aw=1e-4))));
  end VoltageQControl_taw1em4;
  model VoltageQControl_taw1em5
    extends REECA1_Z.REECA1VoltageQControl_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-5), pI_No_Windup_notVariable(T_aw=1e-5))));
  end VoltageQControl_taw1em5;
  model VoltageQControl_taw1em6
    extends REECA1_Z.REECA1VoltageQControl_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-6), pI_No_Windup_notVariable(T_aw=1e-6))));
  end VoltageQControl_taw1em6;
  model VoltageControl_taw1em4
    extends REECA1_Z.REECA1VoltageControl_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-4), pI_No_Windup_notVariable(T_aw=1e-4))));
  end VoltageControl_taw1em4;
  model VoltageControl_taw1em5
    extends REECA1_Z.REECA1VoltageControl_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-5), pI_No_Windup_notVariable(T_aw=1e-5))));
  end VoltageControl_taw1em5;
  model VoltageControl_taw1em6
    extends REECA1_Z.REECA1VoltageControl_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-6), pI_No_Windup_notVariable(T_aw=1e-6))));
  end VoltageControl_taw1em6;
  model VoltageControlP_taw1em4
    extends REECA1_Z.REECA1VoltageControlP_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-4), pI_No_Windup_notVariable(T_aw=1e-4))));
  end VoltageControlP_taw1em4;
  model VoltageControlP_taw1em5
    extends REECA1_Z.REECA1VoltageControlP_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-5), pI_No_Windup_notVariable(T_aw=1e-5))));
  end VoltageControlP_taw1em5;
  model VoltageControlP_taw1em6
    extends REECA1_Z.REECA1VoltageControlP_Z(wind(RenewableController(pI_No_Windup(T_aw=1e-6), pI_No_Windup_notVariable(T_aw=1e-6))));
  end VoltageControlP_taw1em6;
end TAW;
