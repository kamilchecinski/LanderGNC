with Ada.Integer_Text_IO;
with Ada.Real_Time;   use Ada.Real_Time;
with Ada.Text_IO;     use Ada.Text_IO;
with Flight_Bus;
with Flight_Log;
with Guidance;
with Hardware_Status;
with Interfaces;
with Lander_Types;    use Lander_Types;
with Rocket_Sim;
with Sensor_Voter;

package body Flight_Tasks is

   task body Physics_Task is
      Period       : constant Time_Span               := Milliseconds (50);
      Dt           : constant Rocket_Sim.Step_Seconds := 0.05;
      Next_Release : Time                             := Clock;

      Tick_Count : Natural := 0;
      Cmd        : Guidance.Guidance_Output;
      State      : Flight_Bus.Sensor_State;
   begin
      Rocket_Sim.Reset;

      loop
         if not Rocket_Sim.Is_On_Ground then
            Tick_Count := Tick_Count + 1;

            --  Inject +150 m glitch on Altimeter 2 at t = 6.0 s (mid-burn)
            if Tick_Count = 120 then
               Rocket_Sim.Inject_Altimeter_Fault
                 (Sensor => 2,
                  Bias_M => 150.0);
            end if;

            Cmd := Flight_Bus.Bus.Read_Command;
            Rocket_Sim.Step
              (Throttle => Cmd.Throttle,
               RCS      => Cmd.RCS,
               Dt       => Dt);

            State :=
              (Ready        => True,
               Tick         => Tick_Count,
               Raw_Readings => Rocket_Sim.Read_Altimeters,
               True_Alt     => Rocket_Sim.Read_True_Altitude,
               Vel_Y        => Rocket_Sim.Read_Velocity_Y,
               Vel_X        => Rocket_Sim.Read_Velocity_X,
               RP1          => Rocket_Sim.Read_RP1,
               LOX          => Rocket_Sim.Read_LOX,
               On_Ground    => Rocket_Sim.Is_On_Ground);

            Flight_Bus.Bus.Update_Sensors (State);
         end if;

         Next_Release := Next_Release + Period;
         delay until Next_Release;
      end loop;
   end Physics_Task;

   task body Guidance_Task is
      Period       : constant Time_Span := Milliseconds (100);
      Next_Release : Time               := Clock;

      GNC        : Guidance.Guidance_Computer;
      Sensors    : Flight_Bus.Sensor_State;
      Voted_Alt  : Altitude;
      Health     : Sensor_Voter.Sensor_Health;
      Vote_Stat  : Sensor_Voter.Vote_Status;
      Inputs     : Guidance.Sensor_Inputs;
      Output     : Guidance.Guidance_Output;
      Batch      : Guidance.Event_Batch;
      Num_Events : Guidance.Event_Count;
   begin
      Guidance.Reset (GNC);

      loop
         Sensors := Flight_Bus.Bus.Read_Sensors;

         if Sensors.Ready then
            Sensor_Voter.Vote
              (Readings  => Sensors.Raw_Readings,
               Voted_Alt => Voted_Alt,
               Health    => Health,
               Status    => Vote_Stat);

            Inputs :=
              (Tick         => Sensors.Tick,
               Voted_Alt    => Voted_Alt,
               Raw_Readings => Sensors.Raw_Readings,
               Health       => Health,
               Vote_Stat    => Vote_Stat,
               Vel_Y        => Sensors.Vel_Y,
               Vel_X        => Sensors.Vel_X,
               RP1          => Sensors.RP1,
               LOX          => Sensors.LOX);

            Guidance.Update
              (Self       => GNC,
               Inputs     => Inputs,
               Output     => Output,
               Events     => Batch,
               Num_Events => Num_Events);

            Flight_Bus.Bus.Update_Command (Output);

            for I in 1 .. Num_Events loop
               Flight_Log.Log.Push (Batch (I));
            end loop;
         end if;

         Next_Release := Next_Release + Period;
         delay until Next_Release;
      end loop;
   end Guidance_Task;

   task body Black_Box_Task is
      Ev : Flight_Event;
   begin
      loop
         --  Sporadic task: sleeps with 0% CPU until an event is pushed
         Flight_Log.Log.Pop (Ev);

         case Ev.Kind is
            when Phase_Change =>
               Put_Line
                 ("[BLACK BOX | Tick" & Natural'Image (Ev.Tick)
                  & "] PHASE: " & Flight_Phase'Image (Ev.Old_Phase)
                  & " -> " & Flight_Phase'Image (Ev.New_Phase));

            when Sensor_Fault =>
               Put_Line
                 ("[BLACK BOX | Tick" & Natural'Image (Ev.Tick)
                  & "] SENSOR FAULT: Alt"
                  & Sensor_ID'Image (Ev.Failed_Sensor)
                  & " off by" & Altitude'Image (Ev.Deviation_M) & " m");

            when Low_Propellant =>
               Put_Line
                 ("[BLACK BOX | Tick" & Natural'Image (Ev.Tick)
                  & "] LOW FUEL: "
                  & Propellant_Type'Image (Ev.Low_Tank)
                  & " at" & Fuel_Pct'Image (Ev.Remaining_Pct) & "%");

            when Propellant_Depleted =>
               Put_Line
                 ("[BLACK BOX | Tick" & Natural'Image (Ev.Tick)
                  & "] FLAMEOUT: "
                  & Propellant_Type'Image (Ev.Empty_Tank) & " empty");

            when Touchdown_Report =>
               Put_Line
                 ("[BLACK BOX | Tick" & Natural'Image (Ev.Tick)
                  & "] TOUCHDOWN: Vy="
                  & Velocity_Y'Image (Ev.Impact_Vel_Y)
                  & " m/s, Vx="
                  & Velocity_X'Image (Ev.Impact_Vel_X) & " m/s");
         end case;
      end loop;
   end Black_Box_Task;

   task body Telemetry_Task is
      package Alt_IO  is new Ada.Text_IO.Float_IO (Altitude);
      package VelY_IO is new Ada.Text_IO.Float_IO (Velocity_Y);
      package VelX_IO is new Ada.Text_IO.Float_IO (Velocity_X);
      package RP1_IO  is new Ada.Text_IO.Float_IO (RP1_Mass_Kg);
      package LOX_IO  is new Ada.Text_IO.Float_IO (LOX_Mass_Kg);
      package Thr_IO  is new Ada.Text_IO.Integer_IO (Throttle_Pct);
      package U16_IO  is new Ada.Text_IO.Modular_IO (Interfaces.Unsigned_16);

      Period       : constant Time_Span := Milliseconds (300);
      Next_Release : Time               := Clock;

      Snap            : Flight_Bus.Bus_Snapshot;
      Raw_Word        : Interfaces.Unsigned_16;
      Summary_Printed : Boolean := False;

      --  Fixed-width string buffers so each row prints in one Put_Line call
      Tick_Str  : String (1 .. 4);
      Alt_Str   : String (1 .. 7);
      VelY_Str  : String (1 .. 8);
      VelX_Str  : String (1 .. 7);
      Thr_Str   : String (1 .. 3);
      RCS_Str   : String (1 .. 5);
      RP1_Str   : String (1 .. 6);
      LOX_Str   : String (1 .. 6);
      Phase_Str : String (1 .. 12);
      Raw_Str   : String (1 .. 8);
   begin
      Put_Line
        ("Lander GNC Ravenscar Real-Time Simulation (Press Ctrl+C to stop)");
      Put_Line
        ("Tick | Alt (m) | Vy (m/s) | Vx (m/s) | Thr | RCS   |"
         & " RP1 kg | LOX kg | Phase        | Status  ");
      Put_Line
        ("-----+---------+----------+----------+-----+-------+"
         & "--------+--------+--------------+---------");

      loop
         Snap := Flight_Bus.Bus.Read_Snapshot;

         if Snap.Sensors.Ready and then not Summary_Printed then
            Raw_Word := Hardware_Status.To_Raw_Bits (Snap.Command.Status);

            Ada.Integer_Text_IO.Put
              (To => Tick_Str, Item => Snap.Sensors.Tick);
            Alt_IO.Put
              (To => Alt_Str, Item => Snap.Sensors.True_Alt,
               Aft => 2, Exp => 0);
            VelY_IO.Put
              (To => VelY_Str, Item => Snap.Sensors.Vel_Y,
               Aft => 2, Exp => 0);
            VelX_IO.Put
              (To => VelX_Str, Item => Snap.Sensors.Vel_X,
               Aft => 2, Exp => 0);
            Thr_IO.Put
              (To => Thr_Str, Item => Snap.Command.Throttle);
            RP1_IO.Put
              (To => RP1_Str, Item => Snap.Sensors.RP1,
               Aft => 1, Exp => 0);
            LOX_IO.Put
              (To => LOX_Str, Item => Snap.Sensors.LOX,
               Aft => 1, Exp => 0);
            U16_IO.Put
              (To => Raw_Str, Item => Raw_Word, Base => 16);

            case Snap.Command.RCS is
               when Left  => RCS_Str := "LEFT ";
               when Off   => RCS_Str := "OFF  ";
               when Right => RCS_Str := "RIGHT";
            end case;

            case Snap.Command.Phase is
               when Coast        => Phase_Str := "COAST       ";
               when Landing_Burn => Phase_Str := "LANDING_BURN";
               when Touchdown    => Phase_Str := "TOUCHDOWN   ";
               when Abort_Mode   => Phase_Str := "ABORT_MODE  ";
            end case;

            Put_Line
              (Tick_Str & " | " & Alt_Str & " | " & VelY_Str & " | "
               & VelX_Str & " | " & Thr_Str & " | " & RCS_Str & " | "
               & RP1_Str & " | " & LOX_Str & " | " & Phase_Str & " | "
               & Raw_Str);

            if Snap.Sensors.On_Ground
              and then (Snap.Command.Phase = Touchdown
                        or else Snap.Command.Phase = Abort_Mode)
            then
               Put_Line
                 ("=== Ground Contact | Impact Vy:" & VelY_Str
                  & " m/s | Vx:" & VelX_Str
                  & " m/s | Log Overflows:"
                  & Natural'Image (Flight_Log.Log.Overflows) & " ===");
               Put_Line ("Landing complete. Press Ctrl+C to exit.");
               Summary_Printed := True;
            end if;
         end if;

         Next_Release := Next_Release + Period;
         delay until Next_Release;
      end loop;
   end Telemetry_Task;

end Flight_Tasks;