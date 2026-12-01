with Ada.Text_IO;  use Ada.Text_IO;
with Lander_Types; use Lander_Types;
with Sensor_Voter; use Sensor_Voter;

procedure Lander_Gnc is
   package Alt_IO is new Ada.Text_IO.Float_IO (Altitude);

   procedure Test_Vote (Label : in String; Readings : in Altimeter_Readings) is
      Voted  : Altitude;
      Health : Sensor_Health;
      Status : Vote_Status;
   begin
      Vote (Readings => Readings, Voted_Alt => Voted,
            Health   => Health,   Status    => Status);

      Put (Label & " -> Alt: ");
      Alt_IO.Put (Item => Voted, Fore => 5, Aft => 2, Exp => 0);
      Put (" m | Status: " & Vote_Status'Image (Status) & " | OK: ");
      for I in Sensor_ID loop
         Put (Boolean'Image (Health (I)) & " ");
      end loop;
      New_Line;
   end Test_Vote;
begin
   Test_Vote ("All good ", (1 => 1000.0, 2 => 1001.5, 3 => 999.0));
   Test_Vote ("Chain    ", (1 => 100.0,  2 => 104.0,  3 => 108.0));
   Test_Vote ("S2 glitch", (1 => 500.0,  2 => 820.0,  3 => 502.0));
   Test_Vote ("All chaos", (1 => 100.0,  2 => 250.0,  3 => 900.0));
end Lander_Gnc;