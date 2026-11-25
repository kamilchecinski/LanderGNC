package Lander_Types is

   type Mass_Kg     is digits 6 range 0.0 .. 50_000.0;  --  dry + propellant
   type RP1_Mass_Kg is digits 6 range 0.0 .. 1_000.0;
   type LOX_Mass_Kg is digits 6 range 0.0 .. 2_500.0;
   type Fuel_Pct    is digits 6 range 0.0 .. 100.0;

   type Altitude is digits 6 range 0.0 .. 5_000.0;

   type Throttle_Pct is range 0 .. 100;
   subtype Active_Throttle is Throttle_Pct range 40 .. 100;

   type Velocity_X is digits 6 range -50.0 .. 50.0;
   type Velocity_Y is digits 6 range -300.0 .. 100.0;

   type RCS_Command is (Left, Off, Right);
   type Flight_Phase is (Coast, Landing_Burn, Touchdown, Abort_Mode);

   type Sensor_ID is range 1 .. 3;
   type Propellant_Type is (RP1, LOX);

   --  Tag enum that determines which fields exist inside Flight_Event
   type Event_Kind is
     (Phase_Change,
      Sensor_Fault,
      Low_Propellant,
      Propellant_Depleted,
      Touchdown_Report);

   --  Discriminated (variant) record: Kind acts like a type-safe tag
   type Flight_Event (Kind : Event_Kind := Phase_Change) is record
      Tick : Natural := 0;
      case Kind is
         when Phase_Change =>
            Old_Phase : Flight_Phase := Coast;
            New_Phase : Flight_Phase := Coast;

         when Sensor_Fault =>
            Failed_Sensor : Sensor_ID := 1;
            Deviation_M   : Altitude  := 0.0;

         when Low_Propellant =>
            Low_Tank      : Propellant_Type := RP1;
            Remaining_Pct : Fuel_Pct        := 0.0;

         when Propellant_Depleted =>
            Empty_Tank : Propellant_Type := RP1;

         when Touchdown_Report =>
            Impact_Vel_Y : Velocity_Y  := 0.0;
            Impact_Vel_X : Velocity_X  := 0.0;
            Leftover_RP1 : RP1_Mass_Kg := 0.0;
            Leftover_LOX : LOX_Mass_Kg := 0.0;
            
      end case;
   end record;

end Lander_Types;