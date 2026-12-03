package body Guidance is

   use type Sensor_Voter.Vote_Status;
   --  Vehicle & guidance constants matching Rocket_Sim
   Dry_Mass_Kg           : constant Float    := 25_000.0;
   Max_Thrust_N          : constant Float    := 845_000.0;
   Gravity_MPS2          : constant Float    := 9.81;
   Ref_RP1_Kg            : constant Float    := 900.0;
   Ref_LOX_Kg            : constant Float    := 2_100.0;

   --  Hover-slam tuning parameters
   Ignition_Throttle_Pct : constant Float    := 75.0;
   Target_TD_Vel         : constant Float    := -0.5;
   Cutoff_Alt_M          : constant Altitude := 0.15;
   Low_Hover_Alt_M       : constant Altitude := 3.0;
   Low_Hover_Vel_Y       : constant Float    := -0.4;
   RCS_Deadband_MPS      : constant Float    := 0.4;
   Low_Fuel_Pct          : constant Fuel_Pct := 15.0;

   --  Private helper: convert propellant mass to a clamped 0..100 percentage
   function To_Fuel_Pct (Mass_Kg : in Float; Ref_Kg : in Float) return Fuel_Pct
   is
      Raw : constant Float := (Mass_Kg / Ref_Kg) * 100.0;
   begin
      if Raw <= 0.0 then
         return 0.0;
      elsif Raw >= 100.0 then
         return 100.0;
      else
         return Fuel_Pct (Raw);
      end if;
   end To_Fuel_Pct;

   --  Private helper: closed-form suicide burn required throttle (%)
   function Compute_Required_Throttle (Inputs : in Sensor_Inputs) return Float
   is
      Total_Mass : constant Float :=
        Dry_Mass_Kg + Float (Inputs.RP1) + Float (Inputs.LOX);
      V_Curr     : constant Float := Float (Inputs.Vel_Y);
      H_Rem      : Float := Float (Inputs.Voted_Alt) - Float (Cutoff_Alt_M);
      A_Req      : Float;
      Thrust_Req : Float;
   begin
      --  Already moving slower than target touchdown speed (or climbing)
      if V_Curr >= Target_TD_Vel then
         return 0.0;
      end if;

      --  Guard against divide-by-zero right above the pad
      if H_Rem < 0.05 then
         H_Rem := 0.05;
      end if;

      A_Req :=
        ((V_Curr * V_Curr) - (Target_TD_Vel * Target_TD_Vel)) / (2.0 * H_Rem);
      Thrust_Req := Total_Mass * (Gravity_MPS2 + A_Req);

      return (Thrust_Req / Max_Thrust_N) * 100.0;
   end Compute_Required_Throttle;

   procedure Reset (Self : out Guidance_Computer) is
   begin
      Self :=
        (Phase            => Coast,
         Low_RP1_Logged   => False,
         Low_LOX_Logged   => False,
         Empty_RP1_Logged => False,
         Empty_LOX_Logged => False,
         Fault_Logged     => (others => False));
   end Reset;

   function Current_Phase (Self : in Guidance_Computer) return Flight_Phase is
   begin
      return Self.Phase;
   end Current_Phase;

   procedure Update
     (Self       : in out Guidance_Computer;
      Inputs     : in     Sensor_Inputs;
      Output     : out    Guidance_Output;
      Events     : out    Event_Batch;
      Num_Events : out    Event_Count)
   is
      --  Local helper to append an event without overflowing Event_Batch
      procedure Emit (E : in Flight_Event) is
      begin
         if Num_Events < Max_Events_Per_Tick then
            Num_Events          := Num_Events + 1;
            Events (Num_Events) := E;
         end if;
      end Emit;

      Prev_Phase    : constant Flight_Phase := Self.Phase;
      RP1_Pct       : constant Fuel_Pct     :=
        To_Fuel_Pct (Float (Inputs.RP1), Ref_RP1_Kg);
      LOX_Pct       : constant Fuel_Pct     :=
        To_Fuel_Pct (Float (Inputs.LOX), Ref_LOX_Kg);
      Low_RP1       : constant Boolean      := RP1_Pct <= Low_Fuel_Pct;
      Low_LOX       : constant Boolean      := LOX_Pct <= Low_Fuel_Pct;
      No_Propellant : constant Boolean      :=
        Inputs.RP1 = 0.0 or else Inputs.LOX = 0.0;
      No_Consensus  : constant Boolean      :=
        Inputs.Vote_Stat = Sensor_Voter.Critical_No_Consensus;

      Req_Pct      : Float;
      Dev          : Float;
      Cmd_Throttle : Throttle_Pct := 0;
      Cmd_RCS      : RCS_Command  := Off;
   begin
      --  Initialize out batch cleanly before filling active slots
      Num_Events := 0;
      Events     :=
        (others =>
           (Kind      => Phase_Change,
            Tick      => 0,
            Old_Phase => Coast,
            New_Phase => Coast));

      --  1. Check altimeter health and log newly faulted sensors once
      for I in Sensor_ID loop
         if not Inputs.Health (I) and then not Self.Fault_Logged (I) then
            Dev :=
              abs (Float (Inputs.Raw_Readings (I)) - Float (Inputs.Voted_Alt));
            if Dev > Float (Altitude'Last) then
               Dev := Float (Altitude'Last);
            end if;

            Emit
              ((Kind          => Sensor_Fault,
                Tick          => Inputs.Tick,
                Failed_Sensor => I,
                Deviation_M   => Altitude (Dev)));
            Self.Fault_Logged (I) := True;
         elsif Inputs.Health (I) then
            Self.Fault_Logged (I) := False;
         end if;
      end loop;

      --  2. Check bipropellant warnings and depletion (one-shot latches)
      if Low_RP1 and then not Self.Low_RP1_Logged then
         Emit
           ((Kind          => Low_Propellant,
             Tick          => Inputs.Tick,
             Low_Tank      => RP1,
             Remaining_Pct => RP1_Pct));
         Self.Low_RP1_Logged := True;
      end if;

      if Low_LOX and then not Self.Low_LOX_Logged then
         Emit
           ((Kind          => Low_Propellant,
             Tick          => Inputs.Tick,
             Low_Tank      => LOX,
             Remaining_Pct => LOX_Pct));
         Self.Low_LOX_Logged := True;
      end if;

      if Inputs.RP1 = 0.0 and then not Self.Empty_RP1_Logged then
         Emit
           ((Kind       => Propellant_Depleted,
             Tick       => Inputs.Tick,
             Empty_Tank => RP1));
         Self.Empty_RP1_Logged := True;
      end if;

      if Inputs.LOX = 0.0 and then not Self.Empty_LOX_Logged then
         Emit
           ((Kind       => Propellant_Depleted,
             Tick       => Inputs.Tick,
             Empty_Tank => LOX));
         Self.Empty_LOX_Logged := True;
      end if;

      --  3. Flight-phase finite state machine
      case Self.Phase is
         when Coast =>
            if No_Consensus then
               Self.Phase := Abort_Mode;
            elsif Inputs.Voted_Alt <= Cutoff_Alt_M then
               Self.Phase := Touchdown;
            elsif not No_Propellant then
               Req_Pct := Compute_Required_Throttle (Inputs);
               if Req_Pct >= Ignition_Throttle_Pct then
                  Self.Phase := Landing_Burn;
               end if;
            end if;

         when Landing_Burn =>
            if No_Consensus or else No_Propellant then
               Self.Phase := Abort_Mode;
            elsif Inputs.Voted_Alt <= Cutoff_Alt_M
              or else (Inputs.Voted_Alt <= Low_Hover_Alt_M
                       and then Float (Inputs.Vel_Y) >= Low_Hover_Vel_Y)
            then
               Self.Phase := Touchdown;
            end if;

         when Touchdown | Abort_Mode =>
            null;
      end case;

      --  Log phase transition (and touchdown metrics if landing finished)
      if Self.Phase /= Prev_Phase then
         Emit
           ((Kind      => Phase_Change,
             Tick      => Inputs.Tick,
             Old_Phase => Prev_Phase,
             New_Phase => Self.Phase));

         if Self.Phase = Touchdown then
            Emit
              ((Kind         => Touchdown_Report,
                Tick         => Inputs.Tick,
                Impact_Vel_Y => Inputs.Vel_Y,
                Impact_Vel_X => Inputs.Vel_X,
                Leftover_RP1 => Inputs.RP1,
                Leftover_LOX => Inputs.LOX));
         end if;
      end if;

      --  4. Compute actuator commands from the finalized phase
      if Self.Phase = Landing_Burn then
         Req_Pct := Compute_Required_Throttle (Inputs);
         if Req_Pct <= Float (Active_Throttle'First) then
            Cmd_Throttle := Active_Throttle'First;
         elsif Req_Pct >= Float (Active_Throttle'Last) then
            Cmd_Throttle := Active_Throttle'Last;
         else
            Cmd_Throttle := Active_Throttle (Req_Pct);
         end if;
      else
         Cmd_Throttle := 0;
      end if;

      if Self.Phase = Coast or else Self.Phase = Landing_Burn then
         if Float (Inputs.Vel_X) > RCS_Deadband_MPS then
            Cmd_RCS := Left;
         elsif Float (Inputs.Vel_X) < -RCS_Deadband_MPS then
            Cmd_RCS := Right;
         else
            Cmd_RCS := Off;
         end if;
      else
         Cmd_RCS := Off;
      end if;

      --  5. Pack output record and 16-bit hardware telemetry register
      Output :=
        (Phase    => Self.Phase,
         Throttle => Cmd_Throttle,
         RCS      => Cmd_RCS,
         Status   =>
           (Phase          => Self.Phase,
            RCS            => Cmd_RCS,
            Altimeter_1_OK => Inputs.Health (1),
            Altimeter_2_OK => Inputs.Health (2),
            Altimeter_3_OK => Inputs.Health (3),
            Engine_Lit     => Cmd_Throttle > 0,
            Low_RP1        => Low_RP1,
            Low_LOX        => Low_LOX,
            Reserved       => 0));
   end Update;

end Guidance;