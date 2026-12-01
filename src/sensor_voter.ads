with Lander_Types; use Lander_Types;

package Sensor_Voter is

   type Altimeter_Readings is array (Sensor_ID) of Altitude;
   type Sensor_Health is array (Sensor_ID) of Boolean;

   type Vote_Status is
     (All_Nominal, Degraded_One_Fault, Critical_No_Consensus);

   procedure Vote
     (Readings  : in  Altimeter_Readings;
      Voted_Alt : out Altitude;
      Health    : out Sensor_Health;
      Status    : out Vote_Status;
      Tolerance : in  Altitude := 5.0)
   with
     Post =>
       (if Status = All_Nominal then
          (for all I in Sensor_ID => Health (I)))
       and then
       (if Status = Degraded_One_Fault then
          (for some I in Sensor_ID => Health (I))
          and then (for some I in Sensor_ID => not Health (I)))
       and then
       (if Status = Critical_No_Consensus then
          (for all I in Sensor_ID => not Health (I)));

end Sensor_Voter;