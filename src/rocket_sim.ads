with Lander_Types; use Lander_Types;
with Sensor_Voter;

package Rocket_Sim is

   --  Prevents zero or negative physics time steps at the type level
   subtype Step_Seconds is Float range 0.001 .. 1.0;

   --  Initialize (or restart) a landing drop with custom or default conditions
   procedure Reset
     (Init_Alt   : in Altitude    := 1_000.0;
      Init_Vel_Y : in Velocity_Y  := -80.0;
      Init_Vel_X : in Velocity_X  := 12.0;
      Init_RP1   : in RP1_Mass_Kg := 900.0;
      Init_LOX   : in LOX_Mass_Kg := 2_100.0);

   --  Advance 1D vertical + RCS horizontal kinematics and burn propellant
   procedure Step
     (Throttle : in Throttle_Pct;
      RCS      : in RCS_Command;
      Dt       : in Step_Seconds);

   --  Fault injection: add a constant meter offset to one altimeter
   procedure Inject_Altimeter_Fault
     (Sensor : in Sensor_ID;
      Bias_M : in Float);

   procedure Clear_Altimeter_Faults;

   --  Simulated triple-redundant altimeter bus (includes noise + faults)
   function Read_Altimeters return Sensor_Voter.Altimeter_Readings;

   --  Truth & vehicle state queries
   function Read_True_Altitude return Altitude;
   function Read_Velocity_Y    return Velocity_Y;
   function Read_Velocity_X    return Velocity_X;
   function Read_RP1           return RP1_Mass_Kg;
   function Read_LOX           return LOX_Mass_Kg;
   function Has_Flameout       return Boolean;
   function Is_On_Ground       return Boolean;

end Rocket_Sim;