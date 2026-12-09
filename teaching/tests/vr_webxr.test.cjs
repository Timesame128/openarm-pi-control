// Simulate PICO's xr-standard hand controllers and a server that requests one fresh frame.
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");
const { test } = require("node:test");
const source = fs.readFileSync(path.join(__dirname, "../collection/vr.html"), "utf8")
  .split("<script>")[1].split("</script>")[0];

function makeController(handedness, x) {
  const buttons = Array.from({ length: 6 }, () => ({ value: 0, pressed: false }));
  const gripSpace = {transform:{position:{x,y:2,z:-1}, orientation:{x:0,y:0,z:0,w:1}}};
  return {handedness, gripSpace, targetRayMode:"tracked-pointer",
    gamepad:{mapping:"xr-standard", buttons, connected:true}};
}

async function start(hand, inputSources) {
  const nodes = { "#enter": {}, "#state": {}, "#title": {}, "#help": {} };
  let ws, tick, requestId = 0;
  const sent = [];
  const gl = new Proxy({getShaderParameter:()=>true, getProgramParameter:()=>true},
    {get: (t, k) => t[k] || (() => {})});
  const session = {inputSources, visibilityState:"visible", addEventListener(){},
    updateRenderState(){}, requestReferenceSpace: async () => ({ addEventListener(){} }),
    requestAnimationFrame(fn){ tick = fn; }};
  const xr = {isSessionSupported:async m=>m==="immersive-vr",requestSession:async()=>session};
  const document = { querySelector: id=>nodes[id], createElement:()=>({getContext:()=>gl}) };
  class WebSocket {
    static OPEN = 1;
    constructor(){ws=this;this.readyState=1;}
    send(msg){sent.push(JSON.parse(msg));}
    close(){this.readyState=3;this.onclose();}
  }
  vm.runInNewContext(source.replace("__HAND__", hand).replace("__PREVIEW__", "true"), {
    document, navigator:{xr}, WebSocket, location:{host:"127.0.0.1:8765"}, XRWebGLLayer:class {}
  });
  await nodes["#enter"].onclick();
  const frame = {getViewerPose:()=>({views:[]}), getPose:space=>space};
  function request(){
    ws.onmessage({data:JSON.stringify({seq:++requestId})});
    tick(80*requestId,frame);
    assert.equal(sent.at(-1).seq,requestId);
    return sent.at(-1).hands;
  }
  return {ws, session, request, sent, tick:()=>tick(180,frame)};
}

for (const hand of ["right", "left"]) test("PICO " + hand, async () => {
  const controller = makeController(hand,1);
  const buttons = controller.gamepad.buttons;
  const {ws, session, request, sent, tick} = await start(hand,[controller]);
  assert.equal(request()[hand].grip,false);
  buttons[0].value=.62; buttons[1].pressed=buttons[4].pressed=true;
  assert.deepEqual(request()[hand], {hand,tracked:true,p:[1,2,-1],q:[0,0,0,1],grip:true,
    trigger:.62,record:true,fail:false});
  tick();
  assert.equal(sent.length,2);
  buttons[4].pressed=false;buttons[5].pressed=true;
  assert.equal(request()[hand].fail,true);
  controller.gripSpace.emulatedPosition=true;
  assert.deepEqual(request()[hand],{hand,tracked:false});
  controller.gripSpace.emulatedPosition=false;
  controller.gamepad.connected=false;
  assert.equal(request()[hand].tracked,false);
  session.inputSources=[makeController(hand==="left"?"right":"left",2)];
  assert.deepEqual(request(),{[hand]:{hand,tracked:false}});
  assert.equal(ws.readyState,1);
});

test("PICO uses handedness across reordering, loss and replacement", async () => {
  const left=makeController("left",-1),right=makeController("right",1);
  right.gamepad.buttons[0].value=.81;
  left.gamepad.buttons[1].pressed=true;
  const {session,request,ws}=await start("both",[right,left]);
  const first=request();
  assert.equal(first.right.p[0],1);
  assert.equal(first.left.p[0],-1);
  assert.equal(first.right.trigger,.81);
  assert.equal(first.left.trigger,0);
  assert.equal(first.left.grip,true);
  assert.equal(first.right.grip,false);
  session.inputSources=[left,right];
  assert.deepEqual(request(),first);
  session.inputSources=[right];
  assert.deepEqual(request(),{left:{hand:"left",tracked:false},right:first.right});
  session.inputSources=[right,left];
  assert.deepEqual(request(),first);
  session.inputSources=[left,makeController("right",3)];
  assert.deepEqual(request(),{left:first.left,right:{hand:"right",tracked:false}});
  assert.equal(request().right.p[0],3);
  session.inputSources.push(right);
  assert.deepEqual(request(),{left:first.left,right:{hand:"right",tracked:false}});
  assert.equal(ws.readyState,1);
});
