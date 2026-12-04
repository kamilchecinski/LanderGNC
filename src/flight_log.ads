with Lander_Types; use Lander_Types;
with Ring_Buffers;
with System;

package Flight_Log is

   --  (Guidance_Task = 15, Black_Box_Task = 10, Telemetry_Task = 5)
   Log_Ceiling : constant System.Priority := 15;

   package Event_Buffers is new Ring_Buffers
     (Element_Type => Flight_Event,
      Capacity     => 32);

   protected Log with Priority => Log_Ceiling is
      procedure Push (Item : Flight_Event);
      entry Pop (Item : out Flight_Event);
      function Overflows return Natural;
   private
      Buffer    : Event_Buffers.Ring_Buffer;
      Has_Items : Boolean := False;
   end Log;

end Flight_Log;