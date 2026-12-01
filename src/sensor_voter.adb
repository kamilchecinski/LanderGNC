package body Sensor_Voter is

   --  Private helper: returns the middle of 3 values as a safe fallback
   function Median (R : Altimeter_Readings) return Altitude is
      A : constant Altitude := R (1);
      B : constant Altitude := R (2);
      C : constant Altitude := R (3);
   begin
      if (A >= B and then A <= C) or else (A <= B and then A >= C) then
         return A;
      elsif (B >= A and then B <= C) or else (B <= A and then B >= C) then
         return B;
      else
         return C;
      end if;
   end Median;

   procedure Vote
     (Readings  : in  Altimeter_Readings;
      Voted_Alt : out Altitude;
      Health    : out Sensor_Health;
      Status    : out Vote_Status;
      Tolerance : in  Altitude := 5.0)
   is
      Agree_12 : constant Boolean :=
        abs (Readings (1) - Readings (2)) <= Tolerance;
      Agree_13 : constant Boolean :=
        abs (Readings (1) - Readings (3)) <= Tolerance;
      Agree_23 : constant Boolean :=
        abs (Readings (2) - Readings (3)) <= Tolerance;

      --  Unconstrained base type prevents overflow when summing altitudes
      Sum : Altitude'Base;
   begin
      if (Agree_12 and then Agree_13)
        or else (Agree_12 and then Agree_23)
        or else (Agree_13 and then Agree_23)
      then
         --  All 3 agree (or form a consistent chain within tolerance)
         Sum       := Readings (1) + Readings (2) + Readings (3);
         Voted_Alt := Sum / 3.0;
         Health    := (others => True);
         Status    := All_Nominal;

      elsif Agree_12 then
         --  Sensor 3 is the outlier
         Sum       := Readings (1) + Readings (2);
         Voted_Alt := Sum / 2.0;
         Health    := (1 => True, 2 => True, 3 => False);
         Status    := Degraded_One_Fault;

      elsif Agree_13 then
         --  Sensor 2 is the outlier
         Sum       := Readings (1) + Readings (3);
         Voted_Alt := Sum / 2.0;
         Health    := (1 => True, 2 => False, 3 => True);
         Status    := Degraded_One_Fault;

      elsif Agree_23 then
         --  Sensor 1 is the outlier
         Sum       := Readings (2) + Readings (3);
         Voted_Alt := Sum / 2.0;
         Health    := (1 => False, 2 => True, 3 => True);
         Status    := Degraded_One_Fault;

      else
         --  All 3 disagree: flag critical fault, fall back to median value
         Voted_Alt := Median (Readings);
         Health    := (others => False);
         Status    := Critical_No_Consensus;
      end if;
   end Vote;

end Sensor_Voter;