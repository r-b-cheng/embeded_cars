// Independent audit of committed fixed-route CSV data; no simulation or app changes.
import { readFileSync } from "node:fs";
function audit(metricsText,tasksText) {
  function read(s) {
    const [head,...lines]=s.trim().split(/\r?\n/);
    const keys=head.split(",");
    return lines.map(line=>{
      const fields=line.split(",");
      if(fields.length!==keys.length) throw Error("Unexpected CSV width");
      return Object.fromEntries(keys.map((key,i)=>[key,fields[i]]));
    });
  }
  function assert(b,msg){if(!b)throw Error(msg)}
  function index(rows,key){const m=new Map();for(const row of rows){const k=key(row);if(m.has(k))throw Error("Duplicate "+k);m.set(k,row)}return m}
  const m=read(metricsText),t=read(tasksText);
  const key=x=>[x.scene,x.seed,x.profile,x.protocol].join("/");
  const route=index(m,x=>key(x)+"/"+x.group);
  const task=index(t,x=>key(x)+"/"+x.checkpoint+"/"+x.group);
  const groups=["manual","stationary","active"];
  const protocols=["live3","legacy7"],profiles=["nominal","stress"];
  const scenes=["room","box","L","T","slant","staggered"];
  const pairs=[];
  let stationMatches=0,routeMatches=0;
  for(const protocol of protocols)for(const profile of profiles)for(const scene of scenes)for(let seed=100;seed<=104;seed++){
    const k=[scene,seed,profile,protocol].join("/");
    const p=Object.fromEntries(groups.map(g=>[g,route.get(k+"/"+g)]));
    assert(groups.every(g=>p[g]),"Missing route "+k);
    assert(groups.every(g=>p[g].planned_stops===p.manual.planned_stops),"Planned stop mismatch "+k);
    assert(groups.every(g=>(p[g].completed==="true") === (+p[g].manual_stops===+p[g].planned_stops&&+p[g].contacts===0)),"Completion mismatch "+k);
    for(const g of ["active","stationary"]){
      const a=[1,2,3].map(cp=>task.get(k+"/"+cp+"/"+g));
      assert(a.every(Boolean),"Missing station "+k+"/"+g);
      assert(a.reduce((s,x)=>s+ +x.extra_frames,0)===+p[g].extra_frames,"Route/task frame mismatch "+k+"/"+g);
      for(const [field,routeField] of [["started","tasks_started"],["estimated_return","estimated_returns"],["true_return","true_returns"]]){
        assert(a.filter(x=>x[field]==="true").length===+p[g][routeField],"Route/task count mismatch "+k+"/"+g+"/"+field);
      }
    }
    if(p.active.extra_frames===p.stationary.extra_frames)routeMatches++;
    for(const cp of [1,2,3]){
      const a=task.get(k+"/"+cp+"/active"),s=task.get(k+"/"+cp+"/stationary");
      assert(a.op===s.op,"Checkpoint mismatch "+k);
      assert(+s.matched_target===+a.extra_frames,"Stationary target mismatch "+k);
      if(a.extra_frames===s.extra_frames)stationMatches++;
    }
    pairs.push(p);
  }
  assert(m.length===360&&t.length===720&&pairs.length===120,"Unexpected trial count");
  const mean=(rows,k)=>rows.reduce((s,x)=>s+ +x[k],0)/rows.length;
  const yes=(rows,k)=>rows.filter(x=>x[k]==="true").length;
  const fmt=(n,d=3)=>n.toFixed(d);
  const signed=n=>(n>=0?"+":"")+fmt(n);
  const contrast=(p,g)=>{const d=p.map(x=>+x.active.f1- +x[g].f1);return [d.reduce((s,x)=>s+x,0)/d.length,d.filter(x=>x>1e-9).length,d.filter(x=>Math.abs(x)<=1e-9).length,d.filter(x=>x< -1e-9).length]};
  const output=[];
  const line=s=>output.push(s);
  line("# Fixed-route experiment — independent result audit\n");
  line("This supplement recomputes the committed fixed-route data without rerunning or altering the simulator, production controller, Android App, or MCU firmware. It retains every route, including the incomplete legacy7 stress T route. It uses the original seed range 100–104 and both noise profiles. The prior 11-page [report](fixed_route_algorithm_report.pdf) contains route diagrams and representative maps. The [benchmark CI](https://github.com/r-b-cheng/embeded_cars/actions/runs/48192953644) and [report CI](https://github.com/r-b-cheng/embeded_cars/actions/runs/48193753254) completed successfully.\n");
  line("## Integrity and fairness checks\n");
  line(`- ${m.length} unique route rows, ${t.length} unique station rows, ${pairs.length} complete three-group comparisons. Planned stops, completion labels, checkpoint indices and route/task counts agree.\n- Active vs stationary accepted supplementary frame counts match on ${routeMatches}/120 routes and ${stationMatches}/360 stations. Three-bearing and seven-bearing manual protocols are analyzed separately.\n- The comparison matches accepted supplementary keyframes, not raw echo count, manual keyframe acceptance, distance or time. The manual tracker uses simulator truth to follow marked stops, and simulated operator rejoin preserves odometry.\n`);
  line("## Paired final map F1\n\n| Protocol | Noise | N | Active − manual | W/T/L | Active − stationary | W/T/L |\n|---|---|---:|---:|---:|---:|---:|");
  for(const protocol of protocols)for(const profile of ["all",...profiles]){
    const p=pairs.filter(x=>x.active.protocol===protocol&&(profile==="all"||x.active.profile===profile));
    const a=contrast(p,"manual"),b=contrast(p,"stationary");
    line(`| ${protocol} | ${profile} | ${p.length} | ${signed(a[0])} | ${a.slice(1).join("/")} | ${signed(b[0])} | ${b.slice(1).join("/")} |`);
  }
  line("\n## Per-scene results (both noise profiles, ten trials per group)\n\n| Protocol | Scene | Manual F1 | Stationary F1 | Active F1 | Active − stationary | Active true return / 30 |\n|---|---|---:|---:|---:|---:|---:|");
  for(const protocol of protocols)for(const scene of scenes){
    const p=pairs.filter(x=>x.active.protocol===protocol&&x.active.scene===scene);
    line(`| ${protocol} | ${scene} | ${groups.map(g=>fmt(mean(p.map(x=>x[g]),"f1"))).join(" | ")} | ${signed(contrast(p,"stationary")[0])} | ${p.reduce((s,x)=>s+ +x.active.true_returns,0)}/30 |`);
  }
  line("\n## Quality, localization and cost per route\n\n| Protocol | Group | Mean F1 | Known % | Precision | Recall | Ghost cells | False-free wall cells | Position RMSE cm | Yaw RMSE deg | Extra frames | Extra s incl. rejoin | Extra m excl. rejoin | Rejoin m | Completed | Contacts |\n|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
  for(const protocol of protocols)for(const g of groups){
    const a=m.filter(x=>x.protocol===protocol&&x.group===g),f=(k,d=3,factor=1)=>fmt(mean(a,k)*factor,d);
    line(`| ${protocol} | ${g} | ${f("f1")} | ${f("known",1,100)} | ${f("precision")} | ${f("recall")} | ${f("ghost",1)} | ${f("false_free",1)} | ${f("xy_rmse_m",1,100)} | ${f("yaw_rmse_deg",1)} | ${f("extra_frames",1)} | ${f("extra_seconds",1)} | ${f("extra_length_m",2)} | ${f("rejoin_length_m",2)} | ${yes(a,"completed")}/${a.length} | ${a.reduce((s,x)=>s+ +x.contacts,0)} |`);
  }
  line("\nPosition and yaw RMSE here are means of per-route RMSE at manual stops, not pooled all-motion RMSE. Known cells count confident free/occupied predictions in the original ROI; more known cells can coexist with incorrect walls.\n");
  line("## Local return diagnostic (started tasks only)\n\nTrue return = no contact, within 30 mm and 3° of physical starting pose. Estimated success for active is the production controller's returned flag. Stationary uses estimated pose tolerance. Compare the flag with the simulated truth:\n\n| Protocol | Group | Started | Both pass | Estimated pass, truth fail | Estimated fail, truth pass | Both fail | True return % | Mean true error mm | Mean true yaw error deg | True radius > 0.5 m |\n|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|");
  for(const protocol of protocols)for(const g of ["active","stationary"]){
    const a=t.filter(x=>x.protocol===protocol&&x.group===g&&x.started==="true"),c=(e,v)=>a.filter(x=>x.estimated_return===e&&x.true_return===v).length;
    line(`| ${protocol} | ${g} | ${a.length} | ${c("true","true")} | ${c("true","false")} | ${c("false","true")} | ${c("false","false")} | ${fmt(100*yes(a,"true_return")/a.length,1)} | ${fmt(mean(a,"return_mm"),1)} | ${fmt(mean(a,"return_deg"),1)} | ${a.filter(x=>+x.max_radius_m>.5).length} |`);
  }
  line("\n### Active task terminal outcomes\n\n| Protocol | Terminal status | Count | True returns | Position >30 mm | Yaw >3° |\n|---|---|---:|---:|---:|---:|");
  for(const protocol of protocols){
    const a=t.filter(x=>x.protocol===protocol&&x.group==="active"&&x.started==="true");
    for(const status of [...new Set(a.map(x=>x.status))].sort()){
      const b=a.filter(x=>x.status===status);
      line(`| ${protocol} | ${status} | ${b.length} | ${yes(b,"true_return")} | ${b.filter(x=>+x.return_mm>30).length} | ${b.filter(x=>+x.return_deg>3).length} |`);
    }
  }
  line("\n### Return errors by checkpoint (active only)\n\n| Protocol | Checkpoint | Started | True return | Estimated return | Mean extra frames | Mean local time s | Mean rejoin time s |\n|---|---:|---:|---:|---:|---:|---:|---:|");
  for(const protocol of protocols)for(const cp of [1,2,3]){
    const a=t.filter(x=>x.protocol===protocol&&x.group==="active"&&+x.checkpoint===cp&&x.started==="true");
    line(`| ${protocol} | ${cp} | ${a.length} | ${yes(a,"true_return")} | ${yes(a,"estimated_return")} | ${fmt(mean(a,"extra_frames"),1)} | ${fmt(mean(a,"extra_seconds"),1)} | ${fmt(mean(a,"rejoin_seconds"),1)} |`);
  }
  line("\n## Interpretation and next controlled experiment\n");
  line("The production-like live3 comparison shows a modest average benefit over pure manual scanning but lower mean F1 than matched-count stationary scanning. Active can win individual routes and particular geometries; it should not be described as universally worse. Legacy7 exhibits a larger regression. In live3 the active group increases confident-cell coverage while reducing precision and increasing wall cells incorrectly classified as free. The active position RMSE and return errors are substantially larger. These associations motivate investigating localization error and return feasibility; they do not establish that either caused the entire F1 regression.\n");
  line("Next isolate mechanisms on the same six routes, with new predeclared seeds held out from these 100–104 results: (1) baseline V6; (2) diagnostic map-only oracle pose using the exact recorded scan measurements and physical poses, leaving the actual controller trajectory unchanged; (3) diagnostic planner/odometry oracle with ordinary mapping; (4) compare any improved controller against the existing matched stationary group and a time-budget-matched stationary group. Log pose at each accepted frame, per-checkpoint map scores, return flags, contacts and cost; retain all failures. Oracle conditions are simulation diagnostics, not deployable localization. Do not change production echo-timeout behavior, add stop conditions, or reset odometry when a human rejoins. No causal claim or hardware deployment is justified until these controlled tests and physical validation are performed.\n");
  line("## Reproduce this audit\n\nFrom the repository root (Node.js 18+, no dependencies):\n\n```sh\nnode sonar_mapping/fixed_route_audit.mjs > /tmp/fixed_route_audit.md\n```\n");
  return output.join("\n")+"\n";
}
const root=new URL("./reports/",import.meta.url);
process.stdout.write(audit(readFileSync(new URL("fixed_route_metrics.csv",root),"utf8"),readFileSync(new URL("fixed_route_tasks.csv",root),"utf8")));
