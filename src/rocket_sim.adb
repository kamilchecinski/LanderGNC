package body Rocket_Sim is

   --  Physical constants
   Dry_Mass_Kg    : constant Float := 25_000.0;
   Max_Thrust_N   : constant Float := 845_000.0;
   Max_Flow_Kg_S  : constant Float := 305.0;
   OF_Ratio       : constant Float := 2.36;
   RP1_Fraction   : constant Float := 1.0 / (1.0 + OF_Ratio);
   LOX_Fraction   : constant Float := OF_Ratio / (1.0 + OF_Ratio);
   Gravity_MPS2   : constant Float := 9.81;
   RCS_Accel_MPS2 : constant Float := 2.5;

   --  Small fixed offsets simulating slight altimeter calibration drift
   type Offset_Array is array (Sensor_ID) of Float;
   Nominal_Offsets : constant Offset_Array :=
     (1 => 0.0, 2 => 0.6, 3 => -0.5);

   --  Internal simulation state
   Current_Alt    : Altitude     := 1_000.0;
   Current_Vel_Y  : Velocity_Y   := -80.0;
   Current_Vel_X  : Velocity_X   := 12.0;
   Current_RP1    : RP1_Mass_Kg  := 900.0;
   Current_LOX    : LOX_Mass_Kg  := 2_100.0;
   Altimeter_Bias : Offset_Array := (others => 0.0);
   Flameout       : Boolean      := False;
   On_Ground      : Boolean      := False;

   procedure Reset
     (Init_Alt   : in Altitude    := 1_000.0;
      Init_Vel_Y : in Velocity_Y  := -80.0;
      Init_Vel_X : in Velocity_X  := 12.0;
      Init_RP1   : in RP1_Mass_Kg := 900.0;
      Init_LOX   : in LOX_Mass_Kg := 2_100.0)
   is
   begin
      Current_Alt    := Init_Alt;
      Current_Vel_Y  := Init_Vel_Y;
      Current_Vel_X  := Init_Vel_X;
      Current_RP1    := Init_RP1;
      Current_LOX    := Init_LOX;
      Altimeter_Bias := (others => 0.0);
      Flameout       := False;
      On_Ground      := Init_Alt = 0.0;
   end Reset;

   procedure Step
     (Throttle : in Throttle_Pct;
      RCS      : in RCS_Command;
      Dt       : in Step_Seconds)
   is
      Total_Mass : Float;
      Thrust_N   : Float := 0.0;
      Flow_Kg_S  : Float;
      Burn_RP1   : Float;
      Burn_LOX   : Float;
      Next_RP1   : Float;
      Next_LOX   : Float;
      Accel_Y    : Float;
      Accel_X    : Float;
      Next_Vel_Y : Float;
      Next_Vel_X : Float;
      Next_Alt   : Float;
   begin
      --  Freeze state on ground contact (preserves impact velocity)
      if On_Ground then
         return;
      end if;

      Total_Mass :=
        Dry_Mass_Kg + Float (Current_RP1) + Float (Current_LOX);

      --  Main engine thrust and bipropellant consumption
      if Throttle > 0 then
         if Current_RP1 > 0.0 and then Current_LOX > 0.0 then
            Thrust_N  := Max_Thrust_N * (Float (Throttle) / 100.0);
            Flow_Kg_S := Max_Flow_Kg_S * (Float (Throttle) / 100.0);
            Burn_RP1  := Flow_Kg_S * RP1_Fraction * Dt;
            Burn_LOX  := Flow_Kg_S * LOX_Fraction * Dt;

            Next_RP1 := Float (Current_RP1) - Burn_RP1;
            Next_LOX := Float (Current_LOX) - Burn_LOX;

            if Next_RP1 <= 0.0 then
               Current_RP1 := 0.0;
               Flameout    := True;
            else
               Current_RP1 := RP1_Mass_Kg (Next_RP1);
            end if;

            if Next_LOX <= 0.0 then
               Current_LOX := 0.0;
               Flameout    := True;
            else
               Current_LOX := LOX_Mass_Kg (Next_LOX);
            end if;
         else
            --  At least one propellant tank is dry: zero thrust
            Thrust_N := 0.0;
            Flameout := True;
         end if;
      end if;

      --  Vertical kinematics (Euler step)
      Accel_Y    := (Thrust_N / Total_Mass) - Gravity_MPS2;
      Next_Vel_Y := Float (Current_Vel_Y) + Accel_Y * Dt;

      if Next_Vel_Y < Float (Velocity_Y'First) then
         Current_Vel_Y := Velocity_Y'First;
      elsif Next_Vel_Y > Float (Velocity_Y'Last) then
         Current_Vel_Y := Velocity_Y'Last;
      else
         Current_Vel_Y := Velocity_Y (Next_Vel_Y);
      end if;

      Next_Alt := Float (Current_Alt) + Float (Current_Vel_Y) * Dt;

      if Next_Alt <= 0.0 then
         Current_Alt := 0.0;
         On_Ground   := True;
      elsif Next_Alt > Float (Altitude'Last) then
         Current_Alt := Altitude'Last;
      else
         Current_Alt := Altitude (Next_Alt);
      end if;

      --  Horizontal kinematics (cold-gas RCS)
      case RCS is
         when Left  => Accel_X := -RCS_Accel_MPS2;
         when Off   => Accel_X := 0.0;
         when Right => Accel_X := RCS_Accel_MPS2;
      end case;

      Next_Vel_X := Float (Current_Vel_X) + Accel_X * Dt;

      if Next_Vel_X < Float (Velocity_X'First) then
         Current_Vel_X := Velocity_X'First;
      elsif Next_Vel_X > Float (Velocity_X'Last) then
         Current_Vel_X := Velocity_X'Last;
      else
         Current_Vel_X := Velocity_X (Next_Vel_X);
      end if;
   end Step;

   procedure Inject_Altimeter_Fault
     (Sensor : in Sensor_ID;
      Bias_M : in Float)
   is
   begin
      Altimeter_Bias (Sensor) := Bias_M;
   end Inject_Altimeter_Fault;

   procedure Clear_Altimeter_Faults is
   begin
      Altimeter_Bias := (others => 0.0);
   end Clear_Altimeter_Faults;

   function Read_Altimeters return Sensor_Voter.Altimeter_Readings is
      Result : Sensor_Voter.Altimeter_Readings;
      Raw    : Float;
   begin
      for I in Sensor_ID loop
         Raw :=
           Float (Current_Alt) + Nominal_Offsets (I) + Altimeter_Bias (I);

         if Raw < Float (Altitude'First) then
            Result (I) := Altitude'First;
         elsif Raw > Float (Altitude'Last) then
            Result (I) := Altitude'Last;
         else
            Result (I) := Altitude (Raw);
         end if;
      end loop;

      return Result;
   end Read_Altimeters;

   function Read_True_Altitude return Altitude is
   begin
      return Current_Alt;
   end Read_True_Altitude;

   function Read_Velocity_Y return Velocity_Y is
   begin
      return Current_Vel_Y;
   end Read_Velocity_Y;

   function Read_Velocity_X return Velocity_X is
   begin
      return Current_Vel_X;
   end Read_Velocity_X;

   function Read_RP1 return RP1_Mass_Kg is
   begin
      return Current_RP1;
   end Read_RP1;

   function Read_LOX return LOX_Mass_Kg is
   begin
      return Current_LOX;
   end Read_LOX;

   function Has_Flameout return Boolean is
   begin
      return Flameout;
   end Has_Flameout;

   function Is_On_Ground return Boolean is
   begin
      return On_Ground;
   end Is_On_Ground;

end Rocket_Sim;