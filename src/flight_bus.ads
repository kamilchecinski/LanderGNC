with Guidance;
with Lander_Types; use Lander_Types;
with Sensor_Voter;
with System;

package Flight_Bus is

   --  (Physics_Task = 20, Guidance_Task = 15, Telemetry_Task = 5)
   Bus_Ceiling : constant System.Priority := 20;

   type Sensor_State is record
      Ready        : Boolean                         := False;
      Tick         : Natural                         := 0;
      Raw_Readings : Sensor_Voter.Altimeter_Readings :=
        (others => 1_000.0);
      True_Alt     : Altitude                        := 1_000.0;
      Vel_Y        : Velocity_Y                      := -80.0;
      Vel_X        : Velocity_X                      := 12.0;
      RP1          : RP1_Mass_Kg                     := 900.0;
      LOX          : LOX_Mass_Kg                     := 2_100.0;
      On_Ground    : Boolean                         := False;
   end record;

   type Bus_Snapshot is record
      Sensors : Sensor_State;
      Command : Guidance.Guidance_Output;
   end record;

   protected Bus with Priority => Bus_Ceiling is
      procedure Update_Sensors (State : Sensor_State);
      procedure Update_Command (Cmd : Guidance.Guidance_Output);

      function Read_Sensors  return Sensor_State;
      function Read_Command  return Guidance.Guidance_Output;
      function Read_Snapshot return Bus_Snapshot;
   private
      Current_Sensors : Sensor_State;
      Current_Command : Guidance.Guidance_Output;
   end Bus;

end Flight_Bus;