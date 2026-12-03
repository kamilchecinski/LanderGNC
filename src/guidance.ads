with Hardware_Status;
with Lander_Types; use Lander_Types;
with Sensor_Voter;

package Guidance is

   --  Fixed-capacity event batch returned per tick (zero heap allocation)
   Max_Events_Per_Tick : constant := 4;
   subtype Event_Count is Natural range 0 .. Max_Events_Per_Tick;
   subtype Event_Index is Positive range 1 .. Max_Events_Per_Tick;
   type Event_Batch is array (Event_Index) of Flight_Event;

   --  Everything the flight computer is allowed to observe on one tick
   type Sensor_Inputs is record
      Tick         : Natural                         := 0;
      Voted_Alt    : Altitude                        := 0.0;
      Raw_Readings : Sensor_Voter.Altimeter_Readings := (others => 0.0);
      Health       : Sensor_Voter.Sensor_Health      := (others => True);
      Vote_Stat    : Sensor_Voter.Vote_Status        :=
        Sensor_Voter.All_Nominal;
      Vel_Y        : Velocity_Y                      := 0.0;
      Vel_X        : Velocity_X                      := 0.0;
      RP1          : RP1_Mass_Kg                     := 0.0;
      LOX          : LOX_Mass_Kg                     := 0.0;
   end record;

   --  Actuator commands and packed 16-bit telemetry produced each tick
   type Guidance_Output is record
      Phase    : Flight_Phase := Coast;
      Throttle : Throttle_Pct := 0;
      RCS      : RCS_Command  := Off;
      Status   : Hardware_Status.Status_Word;
   end record;

   --  Private state machine: callers cannot corrupt phase or event latches
   type Guidance_Computer is private;

   procedure Reset (Self : out Guidance_Computer);

   function Current_Phase (Self : in Guidance_Computer) return Flight_Phase;

   procedure Update
     (Self       : in out Guidance_Computer;
      Inputs     : in     Sensor_Inputs;
      Output     : out    Guidance_Output;
      Events     : out    Event_Batch;
      Num_Events : out    Event_Count)
   with
     Post =>
       --  1. Engine must be off outside Landing_Burn
       (if Output.Phase /= Landing_Burn then Output.Throttle = 0)
       and then
       --  2. Lit Merlin engine must respect the 40% minimum throttle floor
       (if Output.Phase = Landing_Burn then
          Output.Throttle in Active_Throttle)
       and then
       --  3. Terminal states must disable cold-gas RCS thrusters
       (if Output.Phase = Touchdown or else Output.Phase = Abort_Mode then
          Output.RCS = Off)
       and then
       --  4. Packed 16-bit Status_Word must agree with the command output
       Output.Status.Phase = Output.Phase
       and then Output.Status.Engine_Lit = (Output.Throttle > 0);

private

   type Guidance_Computer is record
      Phase            : Flight_Phase               := Coast;
      Low_RP1_Logged   : Boolean                    := False;
      Low_LOX_Logged   : Boolean                    := False;
      Empty_RP1_Logged : Boolean                    := False;
      Empty_LOX_Logged : Boolean                    := False;
      Fault_Logged     : Sensor_Voter.Sensor_Health := (others => False);
   end record;

end Guidance;