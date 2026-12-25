-- OSRR pose logger (add-on, ours). Reads the scene, does not change its script.
sim=require'sim'
local n,started,f,H,scr,cam,lastState,tdock=0,false
local LIMIT=tonumber(os.getenv('RUN_LIMIT') or '600')
function sysCall_info() return {autoStart=true,menu='osrr'} end
function sysCall_init() end
function sysCall_nonSimulation()
  n=n+1
  if n==20 then sim.startSimulation() end
end
function sysCall_beforeSimulation()
  f=io.open('/out/poses.csv','w'); f:write('t,state'); H={}
  for i=1,6 do H[i]=sim.getObject('/Quadcopter'..i); f:write(string.format(',x%d,y%d,z%d,yaw%d,pitch%d,roll%d',i,i,i,i,i,i)) end
  f:write('\n')
  for i=1,6 do local s=sim.getScript(1,H[i]); if s and s~=-1 then scr=s end end
  cam=sim.createVisionSensor(1+2,{640,480,0,0},{0.05,60,math.rad(60),0.1,0,0,0,0,0,0,0})
  local m=sim.buildPose and nil
  sim.setObjectPosition(cam,{0.35,-1.6,7.2}); sim.setObjectOrientation(cam,{math.rad(-140),0,0})
  f:flush()
end
local function shot(tag)
  sim.handleVisionSensor(cam); local img,res=sim.getVisionSensorImg(cam); sim.saveImage(img,res,0,'/out/'..tag..'.png',-1)
end
function sysCall_sensing()
  local t=sim.getSimulationTime()
  local ok,_,st=pcall(sim.executeScriptString,'State',scr)
  f:write(string.format('%.3f,%s',t,tostring(st)))
  for i=1,6 do local p=sim.getObjectPosition(H[i],sim.handle_world); local e=sim.getObjectOrientation(H[i],sim.handle_world)
    local y,pi,r=sim.alphaBetaGammaToYawPitchRoll(e[1],e[2],e[3])
    f:write(string.format(',%.5f,%.5f,%.5f,%.4f,%.4f,%.4f',p[1],p[2],p[3],math.deg(y),math.deg(pi),math.deg(r))) end
  f:write('\n')
  if st~=lastState then lastState=st; f:flush(); shot(string.format('s%02d_t%05.1f',tonumber(st) or 0,t)) 
    local fin=(os.getenv('FINAL_STATE') and tonumber(os.getenv('FINAL_STATE')))
    if tonumber(st)==fin then tdock=t end end
  if t>LIMIT or (tdock and t>tdock+15) then shot('end'); f:close(); sim.quitSimulator() end
end
