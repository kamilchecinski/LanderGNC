with Ada.Text_IO;     use Ada.Text_IO;
with Hardware_Status; use Hardware_Status;
with Interfaces;
with Lander_Types;    use Lander_Types;

procedure Lander_Gnc is
   package U16_IO is new Ada.Text_IO.Modular_IO (Interfaces.Unsigned_16);

   procedure Print_Event (E : in Flight_Event) is
   begin
      Put ("[Tick" & Natural'Image (E.Tick) & "] ");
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
              ("TOUCHDOWN: Vy=" & Velocity_Y'Image (E.Impact_Vel_Y)
               & " m/s, Vx=" & Velocity_X'Image (E.Impact_Vel_X) & " m/s");
      end case;
   end Print_Event;

   Event  : Flight_Event :=
     (Kind          => Sensor_Fault,
      Tick          => 42,
      Failed_Sensor => 2,
      Deviation_M   => 18.5);

   Status : constant Status_Word :=
     (Phase          => Landing_Burn,  --  bits 0..1 = 01
      RCS            => Right,         --  bits 2..3 = 10
      Altimeter_1_OK => True,          --  bit  4    = 1
      Altimeter_2_OK => False,         --  bit  5    = 0
      Altimeter_3_OK => True,          --  bit  6    = 1
      Engine_Lit     => True,          --  bit  7    = 1
      Low_RP1        => False,         --  bit  8    = 0
      Low_LOX        => True,          --  bit  9    = 1
      Reserved       => 0);            --  bits 10..15 = 000000

   Raw : constant Interfaces.Unsigned_16 := To_Raw_Bits (Status);
begin
   Print_Event (Event);

   --  Overwrite the same variable with a completely different variant
   Event :=
     (Kind         => Touchdown_Report,
      Tick         => 180,
      Impact_Vel_Y => -1.8,
      Impact_Vel_X => 0.2,
      Leftover_RP1 => 85.0,
      Leftover_LOX => 190.0);
   Print_Event (Event);

   Put_Line ("Status_Word'Size (bits):" & Integer'Image (Status_Word'Size));
   Put ("Packed Hex: ");
   U16_IO.Put (Item => Raw, Width => 8, Base => 16);
   New_Line;
   Put ("Packed Bin: ");
   U16_IO.Put (Item => Raw, Width => 16, Base => 2);
   New_Line;
end Lander_Gnc;