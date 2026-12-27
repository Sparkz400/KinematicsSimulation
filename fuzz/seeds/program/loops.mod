MODULE m
 CONST robtarget p1 := [[0,1000,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
 VAR num i;
 PROC main()
  AccSet 50, 100;
  FOR i FROM 3 TO 1 DO
   MoveL p1, v100 \V:=200, z10, tool0;
   WaitTime \InPos, 0.5;
   MoveL [[100,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]], v100, fine, tool0;
  ENDFOR
  SetDO do1, 1;
 ENDPROC
ENDMODULE
