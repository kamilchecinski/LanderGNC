package body Ring_Buffers is

   --  Private helper: advances an index by 1 and wraps back to 0 at the end
   function Next_Index (Idx : in Buffer_Index) return Buffer_Index is
   begin
      if Idx = Buffer_Index'Last then
         return 0;
      else
         return Idx + 1;
      end if;
   end Next_Index;

   function Count (Self : in Ring_Buffer) return Natural is
   begin
      return Self.Item_Count;
   end Count;

   function Is_Empty (Self : in Ring_Buffer) return Boolean is
   begin
      return Self.Item_Count = 0;
   end Is_Empty;

   function Is_Full (Self : in Ring_Buffer) return Boolean is
   begin
      return Self.Item_Count = Capacity;
   end Is_Full;

   function Overflow_Count (Self : in Ring_Buffer) return Natural is
   begin
      return Self.Overflows;
   end Overflow_Count;

   procedure Push
     (Self : in out Ring_Buffer;
      Item : in     Element_Type)
   is
   begin
      --  Always write the incoming item at Tail, then advance Tail
      Self.Items (Self.Tail) := Item;
      Self.Tail              := Next_Index (Self.Tail);

      if Self.Item_Count = Capacity then
         --  Buffer was already full: we just overwrote the oldest element
         --  at Head, so Head must step forward to the new oldest element
         Self.Head      := Next_Index (Self.Head);
         Self.Overflows := Self.Overflows + 1;
      else
         Self.Item_Count := Self.Item_Count + 1;
      end if;
   end Push;

   procedure Pop
     (Self : in out Ring_Buffer;
      Item : out    Element_Type)
   is
   begin
      Item            := Self.Items (Self.Head);
      Self.Head       := Next_Index (Self.Head);
      Self.Item_Count := Self.Item_Count - 1;
   end Pop;

   procedure Clear (Self : in out Ring_Buffer) is
   begin
      Self.Head       := 0;
      Self.Tail       := 0;
      Self.Item_Count := 0;
      Self.Overflows  := 0;
   end Clear;

end Ring_Buffers;