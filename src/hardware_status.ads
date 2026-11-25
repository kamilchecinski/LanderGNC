with Ada.Unchecked_Conversion;
with Interfaces;
with Lander_Types; use Lander_Types;

package Hardware_Status is

   type Reserved_Bits is mod 2**6;

   type Status_Word is record
      Phase          : Flight_Phase  := Coast;
      RCS            : RCS_Command   := Off;
      Altimeter_1_OK : Boolean       := True;
      Altimeter_2_OK : Boolean       := True;
      Altimeter_3_OK : Boolean       := True;
      Engine_Lit     : Boolean       := False;
      Low_RP1        : Boolean       := False;
      Low_LOX        : Boolean       := False;
      Reserved       : Reserved_Bits := 0;
   end record;

   for Status_Word use record
      Phase          at 0 range 0 .. 1;    --  4 states -> 2 bits
      RCS            at 0 range 2 .. 3;    --  3 states -> 2 bits
      Altimeter_1_OK at 0 range 4 .. 4;    --  1 bit
      Altimeter_2_OK at 0 range 5 .. 5;    --  1 bit
      Altimeter_3_OK at 0 range 6 .. 6;    --  1 bit
      Engine_Lit     at 0 range 7 .. 7;    --  1 bit
      Low_RP1        at 0 range 8 .. 8;    --  1 bit
      Low_LOX        at 0 range 9 .. 9;    --  1 bit
      Reserved       at 0 range 10 .. 15;  --  6 bits
   end record;

   --  Compiler rejects the build if the record cannot fit in 16 bits
   for Status_Word'Size use 16;

   --  Reinterpret the 16 packed bits directly as an unsigned 16-bit integer
   function To_Raw_Bits is new Ada.Unchecked_Conversion
     (Source => Status_Word,
      Target => Interfaces.Unsigned_16);

end Hardware_Status;