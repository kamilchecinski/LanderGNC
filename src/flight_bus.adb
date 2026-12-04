package body Flight_Bus is

   protected body Bus is

      procedure Update_Sensors (State : Sensor_State) is
      begin
         Current_Sensors := State;
      end Update_Sensors;

      procedure Update_Command (Cmd : Guidance.Guidance_Output) is
      begin
         Current_Command := Cmd;
      end Update_Command;

      function Read_Sensors return Sensor_State is
      begin
         return Current_Sensors;
      end Read_Sensors;

      function Read_Command return Guidance.Guidance_Output is
      begin
         return Current_Command;
      end Read_Command;

      function Read_Snapshot return Bus_Snapshot is
      begin
         return (Sensors => Current_Sensors,
                 Command => Current_Command);
      end Read_Snapshot;

   end Bus;

end Flight_Bus;