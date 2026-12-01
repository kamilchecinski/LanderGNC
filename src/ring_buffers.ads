generic
   type Element_Type is private;
   Capacity : Positive;
package Ring_Buffers is

   type Ring_Buffer is private;

   --  Read-only queries (declared first so contracts below can call them)
   function Count          (Self : in Ring_Buffer) return Natural;
   function Is_Empty       (Self : in Ring_Buffer) return Boolean;
   function Is_Full        (Self : in Ring_Buffer) return Boolean;
   function Overflow_Count (Self : in Ring_Buffer) return Natural;

   --  Push: adds Item (Option B: overwrites oldest item if full)
   procedure Push
     (Self : in out Ring_Buffer;
      Item : in     Element_Type)
   with
     Post =>
       (if Is_Full (Self)'Old then
          Count (Self) = Capacity
          and then Overflow_Count (Self) = Overflow_Count (Self)'Old + 1
        else
          Count (Self) = Count (Self)'Old + 1
          and then Overflow_Count (Self) = Overflow_Count (Self)'Old);

   --  Pop: removes oldest element and writes it into Item
   procedure Pop
     (Self : in out Ring_Buffer;
      Item : out    Element_Type)
   with
     Pre  => not Is_Empty (Self),
     Post => Count (Self) = Count (Self)'Old - 1;

   procedure Clear (Self : in out Ring_Buffer)
   with
     Post => Is_Empty (Self) and then Overflow_Count (Self) = 0;

private

   subtype Buffer_Index is Natural range 0 .. Capacity - 1;
   type Element_Array is array (Buffer_Index) of Element_Type;

   type Ring_Buffer is record
      Items      : Element_Array;
      Head       : Buffer_Index := 0;
      Tail       : Buffer_Index := 0;
      Item_Count : Natural      := 0;
      Overflows  : Natural      := 0;
   end record;

end Ring_Buffers;