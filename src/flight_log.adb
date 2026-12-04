package body Flight_Log is

   protected body Log is

      procedure Push (Item : Flight_Event) is
      begin
         Event_Buffers.Push (Self => Buffer, Item => Item);
         Has_Items := True;
      end Push;

      entry Pop (Item : out Flight_Event) when Has_Items is
      begin
         Event_Buffers.Pop (Self => Buffer, Item => Item);
         Has_Items := not Event_Buffers.Is_Empty (Buffer);
      end Pop;

      function Overflows return Natural is
      begin
         return Event_Buffers.Overflow_Count (Buffer);
      end Overflows;

   end Log;

end Flight_Log;