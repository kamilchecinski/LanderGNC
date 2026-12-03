with Ada.Integer_Text_IO;
with Ada.Text_IO;     use Ada.Text_IO;
with Guidance;
with Hardware_Status;
with Interfaces;
with Lander_Types;    use Lander_Types;
with Ring_Buffers;
with Rocket_Sim;
with Sensor_Voter;

procedure Lander_Gnc is
   package Alt_IO  is new Ada.Text_IO.Float_IO (Altitude);
   package VelY_IO is new Ada.Text_IO.Float_IO (Velocity_Y);
   package VelX_IO is new Ada.Text_IO.Float_IO (Velocity_X);
   package RP1_IO  is new Ada.Text_IO.Float_IO (RP1_Mass_Kg);
   package LOX_IO  is new Ada.Text_IO.Float_IO (LOX_Mass_Kg);
   package Thr_IO  is new Ada.Text_IO.Integer_IO (Throttle_Pct);
   package U16_IO  is new Ada.Text_IO.Modular_IO (Interfaces.Unsigned_16);

   package Event_Buffers is new Ring_Buffers
     (Element_Type => Flight_Event,
      Capacity     => 16);

   procedure Print_Event (E : in Flight_Event) is
   begin
      Put ("  [Tick" & Natural'Image (E.Tick) & "] ");
      case E.Kind is
         when Phase_Change =>
            Put_Line
              ("PHASE: " & Flight_Phase'Image (E.Old_Phase)
               & " -> " & Flight_Phase'Image (E.New_Phase));
         when Sensor_Fault =>
            Put_Line
              ("SENSOR FAULT: Alt" & Sensor_ID'Image (E.Failed_Sensor)
               & " off by" & Altitude'Image (E.Deviation_M) & " m");
         when Low_Propellant =>
            Put_Line
              ("LOW FUEL: " & Propellant_Type'Image (E.Low_Tank)
               & " at" & Fuel_Pct'Image (E.Remaining_Pct) & "%");
         when Propellant_Depleted =>
            Put_Line
              ("FLAMEOUT: " & Propellant_Type'Image (E.Empty_Tank)
               & " empty");
         when Touchdown_Report =>
            Put_Line
              ("TOUCHDOWN CMD: Vy=" & Velocity_Y'Image (E.Impact_Vel_Y)
               & " m/s, Vx=" & Velocity_X'Image (E.Impact_Vel_X) & " m/s");
      end case;
   end Print_Event;

   Dt         : constant Rocket_Sim.Step_Seconds := 0.05;
   GNC        : Guidance.Guidance_Computer;
   Black_Box  : Event_Buffers.Ring_Buffer;
   Readings   : Sensor_Voter.Altimeter_Readings;
   Voted_Alt  : Altitude;
   Health     : Sensor_Voter.Sensor_Health;
   Vote_Stat  : Sensor_Voter.Vote_Status;
   Inputs     : Guidance.Sensor_Inputs;
   Output     : Guidance.Guidance_Output;
   Batch      : Guidance.Event_Batch;
   Num_Events : Guidance.Event_Count;
   Prev_Phase : Flight_Phase := Coast;
   Ev         : Flight_Event;
   Raw_Word   : Interfaces.Unsigned_16;
begin
   Rocket_Sim.Reset;
   Guidance.Reset (GNC);

   Put_Line ("Tick | Alt (m) |  Vy (m/s) | Vx (m/s) | Thr | RCS   |"
             & " RP1 kg | LOX kg | Phase        | Status");
   Put_Line ("-----+---------+-----------+----------+-----+-------+"
             & "--------+--------+--------------+--------");

   for Tick in 1 .. 600 loop
      --  Inject a +150 m glitch on Altimeter 2 mid-burn (at t = 6.0 s)
      if Tick = 120 then
         Rocket_Sim.Inject_Altimeter_Fault (Sensor => 2, Bias_M => 150.0);
      end if;

      Readings := Rocket_Sim.Read_Altimeters;
      Sensor_Voter.Vote
        (Readings  => Readings,
         Voted_Alt => Voted_Alt,
         Health    => Health,
         Status    => Vote_Stat);

      Inputs :=
        (Tick         => Tick,
         Voted_Alt    => Voted_Alt,
         Raw_Readings => Readings,
         Health       => Health,
         Vote_Stat    => Vote_Stat,
         Vel_Y        => Rocket_Sim.Read_Velocity_Y,
         Vel_X        => Rocket_Sim.Read_Velocity_X,
         RP1          => Rocket_Sim.Read_RP1,
         LOX          => Rocket_Sim.Read_LOX);

      Guidance.Update
        (Self       => GNC,
         Inputs     => Inputs,
         Output     => Output,
         Events     => Batch,
         Num_Events => Num_Events);

      for I in 1 .. Num_Events loop
         Event_Buffers.Push (Black_Box, Batch (I));
      end loop;

      Rocket_Sim.Step
        (Throttle => Output.Throttle,
         RCS      => Output.RCS,
         Dt       => Dt);

      --  Print telemetry every 10 ticks (0.5 s), on phase change, or landing
      if Tick mod 10 = 0
        or else Output.Phase /= Prev_Phase
        or else Rocket_Sim.Is_On_Ground
      then
         Raw_Word := Hardware_Status.To_Raw_Bits (Output.Status);

         Ada.Integer_Text_IO.Put (Item => Tick, Width => 4);
         Put (" | ");
         Alt_IO.Put (Item => Rocket_Sim.Read_True_Altitude,
                     Fore => 4, Aft => 2, Exp => 0);
         Put (" | ");
         VelY_IO.Put (Item => Rocket_Sim.Read_Velocity_Y,
                      Fore => 5, Aft => 2, Exp => 0);
         Put (" | ");
         VelX_IO.Put (Item => Rocket_Sim.Read_Velocity_X,
                      Fore => 4, Aft => 2, Exp => 0);
         Put (" | ");
         Thr_IO.Put (Item => Output.Throttle, Width => 3);
         Put (" | ");
         case Output.RCS is
            when Left  => Put ("LEFT ");
            when Off   => Put ("OFF  ");
            when Right => Put ("RIGHT");
         end case;
         Put (" | ");
         RP1_IO.Put (Item => Rocket_Sim.Read_RP1,
                     Fore => 3, Aft => 1, Exp => 0);
         Put (" | ");
         LOX_IO.Put (Item => Rocket_Sim.Read_LOX,
                     Fore => 4, Aft => 1, Exp => 0);
         Put (" | ");
         case Output.Phase is
            when Coast        => Put ("COAST       ");
            when Landing_Burn => Put ("LANDING_BURN");
            when Touchdown    => Put ("TOUCHDOWN   ");
            when Abort_Mode   => Put ("ABORT_MODE  ");
         end case;
         Put (" | ");
         U16_IO.Put (Item => Raw_Word, Width => 6, Base => 16);
         New_Line;
      end if;

      Prev_Phase := Output.Phase;
      exit when Rocket_Sim.Is_On_Ground;
   end loop;

   New_Line;
   Put_Line ("=== Ground Contact Summary ===");
   Put ("Final Impact Vy: ");
   VelY_IO.Put (Item => Rocket_Sim.Read_Velocity_Y,
                Fore => 4, Aft => 2, Exp => 0);
   Put (" m/s | Final Vx: ");
   VelX_IO.Put (Item => Rocket_Sim.Read_Velocity_X,
                Fore => 3, Aft => 2, Exp => 0);
   Put_Line (" m/s");

   New_Line;
   Put_Line ("=== Black Box Event Log (Overflows:"
             & Natural'Image (Event_Buffers.Overflow_Count (Black_Box))
             & ") ===");
   while not Event_Buffers.Is_Empty (Black_Box) loop
      Event_Buffers.Pop (Self => Black_Box, Item => Ev);
      Print_Event (Ev);
   end loop;
end Lander_Gnc;