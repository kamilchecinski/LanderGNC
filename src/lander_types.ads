package Lander_Types is

   type Mass_Kg     is digits 6 range 0.0 .. 50_000.0; -- dry + propellant
   type RP1_Mass_Kg is digits 6 range 0.0 .. 1_000.0;
   type LOX_Mass_Kg is digits 6 range 0.0 .. 2_500.0;
   type Fuel_Pct is digits 6 range 0.0 .. 100.0;

   type Altitude is digits 6 range 0.0 .. 5000.0;

   type Throttle_Pct is range 0 .. 100;
   subtype Active_Throttle is Throttle_Pct range 40 .. 100;

   type Velocity_X is digits 4 range -50.0 .. 50.0;
   type Velocity_Y is digits 4 range -300.0 .. 100.0;

   type RCS_Command is (Left, Off, Right);

end Lander_Types;   


