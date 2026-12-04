package Flight_Tasks is

   task Physics_Task   with Priority => 20;  --  50 ms periodic plant
   task Guidance_Task  with Priority => 15;  --  100 ms periodic GNC
   task Black_Box_Task with Priority => 10;  --  Event-driven (entry)
   task Telemetry_Task with Priority => 5;   --  300 ms periodic console

end Flight_Tasks;