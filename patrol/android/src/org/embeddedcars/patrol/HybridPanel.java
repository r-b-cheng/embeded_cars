package org.embeddedcars.patrol;

import android.app.AlertDialog;
import android.content.Intent;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Paint;
import android.net.Uri;
import android.os.SystemClock;
import android.widget.ImageView;
import android.widget.TextView;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.RadioButton;
import android.widget.RadioGroup;
import android.text.InputType;
import android.content.SharedPreferences;
import android.widget.Toast;
import java.io.*;
import java.util.Locale;
import org.embeddedcars.sonarmapping.Mapping;

/** Only the opt-in mapping feature; ordinary controls remain MainActivity's. */
final class HybridPanel {
    static final int EXPORT=10;
    private HybridPanel(){}
    private static String readinessIssue(MainActivity a) {
        Frame f=a.last;
        if (!a.online || f==null) return "请回到主屏连接小车，等状态显示「在线」。";
        if (!f.full || !f.peripherals || !"K ".equals(a.wirePrefix))
            return "当前车端未提供 K 协议的完整建图遥测。";
        if (a.mappingBusy() || a.pilot.mode!=Pilot.Mode.IDLE || a.task!=null ||
            a.manual!='S' || a.boardRouteRunning() || !a.boardRoute.isEmpty())
            return "请先结束当前运动任务，点「停车」并等车端显示「待命」。";
        if (a.smart.mode!=SmartPilot.Mode.OFF) return "请在「智能」中关闭智能控制。";
        if (a.boardRouteStop || a.pendingPeripheral!=null) return "正在等待车端确认指令，请稍后重试。";
        if (!f.imuReady) return "IMU 尚未就绪，请保持车身静止。";
        if (!f.parked()) return "请点「停车」，等车端显示「待命」。当前状态：" + Frame.STATES[f.state];
        if (a.diagnosticAngle!=null || !f.sonarEnabled || f.servoMode!=0)
            return "请在「外设」中选择「自动扫描」，勾选「开启超声测距」并点「应用」。";
        return null;
    }

    private static void startManualDialog(MainActivity a) {
        String instructions = "当前车位将作为独立混合图的原点。主屏巡逻图请从「地图 → 开始新测区」创建。";
        if (a.hybrid!=null) instructions += " 开始后会替换此前的混合地图。";
        final String prompt = instructions;
        String initialIssue=readinessIssue(a);
        AlertDialog dialog=new AlertDialog.Builder(a).setTitle("开始新会话")
            .setMessage(initialIssue==null ? prompt : prompt+"\n\n"+initialIssue)
            .setNegativeButton("取消",null).setPositiveButton("开始",null).create();
        dialog.show();
        dialog.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener(v -> {
            String issue=readinessIssue(a);
            if (issue!=null) {
                dialog.setMessage(prompt+"\n\n"+issue);
                return;
            }
            a.hybrid=newSession(a);
            a.note("HYBRID","start manual mapping session");
            a.pilot.status="人工建图已开启 · 停稳约 4 秒采样";
            a.render();
            dialog.dismiss();
        });
    }
    static void message(MainActivity a,String text){Toast.makeText(a,text,Toast.LENGTH_LONG).show();}
    private static HybridSonar newSession(MainActivity a) {
        a.taskId = a.taskId % 65535 + 1; // Break continuity with forward segments in the previous session.
        HybridSonar h=new HybridSonar(a.last,HybridSonar.STRATEGY,f -> a.grid.mapPose(f));
        SharedPreferences prefs=a.getPreferences(0);
        for(int side=1;side<=2;side++) h.bearingOffsets[side]=prefs.getFloat("hybrid_wall_angle_"+side,0);
        h.onWallSample=()->{
            if(h.wall.complete()) prefs.edit().putFloat("hybrid_wall_angle_"+h.wall.side,(float)h.wall.offset).apply();
            message(a,h.status);
            a.note("WALL_CAL",h.status);
        };
        return h;
    }
    private static void wallDialog(MainActivity a, boolean newCalibration) {
        HybridSonar previous=a.hybrid;
        LinearLayout form=new LinearLayout(a);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(a.dp(20),0,a.dp(20),0);
        RadioGroup sides=new RadioGroup(a);
        RadioButton left=new RadioButton(a), right=new RadioButton(a);
        left.setText("墙在左侧"); right.setText("墙在右侧");
        sides.setOrientation(LinearLayout.HORIZONTAL);
        sides.addView(left); sides.addView(right);
        if(newCalibration) form.addView(sides);
        EditText distance=new EditText(a);
        distance.setHint("探头中心到墙的垂距（厘米）");
        distance.setSingleLine(true);
        distance.setInputType(InputType.TYPE_CLASS_NUMBER|InputType.TYPE_NUMBER_FLAG_DECIMAL);
        form.addView(distance);
        String prompt=newCalibration
            ?"将建立新的混合建图会话。把车与一段直墙摆平行，用尺量探头中心到墙面的垂直距离。共记录三个停车点。"
            :"沿同一面直墙向前至少 20 cm，车头仍与墙平行。停车后重新尺量并输入本点垂距。";
        AlertDialog d=new AlertDialog.Builder(a).setTitle(newCalibration?"起点靠墙校准":"记录靠墙参考点")
            .setMessage(prompt).setView(form).setNegativeButton("取消",null).setPositiveButton("记录本点",null).create();
        d.show();
        d.getButton(AlertDialog.BUTTON_POSITIVE).setOnClickListener(v->{
            String issue=readinessIssue(a);
            if(issue!=null) {message(a,issue);return;}
            if(newCalibration && !left.isChecked() && !right.isChecked()) {message(a,"请选择墙所在的一侧");return;}
            try {
                double metres=Double.parseDouble(distance.getText().toString().trim())/100.0;
                HybridSonar h=newCalibration?newSession(a):previous;
                if(newCalibration) h.wall=new WallCalibration(left.isChecked()?1:2);
                if(h==null||!h.open||(!newCalibration && h!=a.hybrid)) {message(a,"请重新开始靠墙校准");return;}
                h.requestReference(a.last,metres);
                a.hybrid=h;
                d.dismiss();
                message(a,h.status);
            } catch(NumberFormatException ex){distance.setError("请输入厘米数，例如 30.5");}
              catch(IllegalArgumentException ex){message(a,ex.getMessage());}
        });
    }
    static void dialog(MainActivity a){
        HybridSonar h=a.hybrid;
        String title=h==null?"混合建图 · 新建会话":h.summary();
        String[] items={"开始新的人工建图会话","在当前位置自主补图并返回","查看共享概率地图","停止自主任务（保留地图）","结束会话并导出 CSV",h!=null&&h.open&&h.calibrating()?"记录靠墙参考点（"+h.wall.count+"/3）":"起点靠墙校准","校正车头方向 / 车位"};
        new AlertDialog.Builder(a).setTitle(title).setItems(items,(d,n)->{
            if(n==0){
                startManualDialog(a);
            } else if(n==6){
                a.alignMapDialog();
            } else if(n==5){
                wallDialog(a,h==null||!h.open||!h.calibrating());
            } else if(n==1){
                startAutoDialog(a);
            } else if(n==2) show(a);
            else if(n==3){if(a.hybridActive()){a.boardRouteStop=true;a.halt("用户停止自主补图");}}
            else if(n==4){
                if(a.hybrid==null){message(a,"暂无混合地图");return;}
                a.halt("结束混合建图会话");a.hybrid.end();
                Intent intent=new Intent(Intent.ACTION_CREATE_DOCUMENT).setType("text/csv")
                    .addCategory(Intent.CATEGORY_OPENABLE).putExtra(Intent.EXTRA_TITLE,"hybrid-sonar-map.csv");
                a.startActivityForResult(intent,EXPORT);
            }
        }).setNegativeButton("关闭",null).show();
    }
    static void startAutoDialog(MainActivity a) {
        HybridSonar h=a.hybrid;
        if(h!=null && h.open && h.calibrating()){message(a,"请先完成三个靠墙参考点");return;}
        boolean create=h==null || !h.open;
        String issue=readinessIssue(a);
        if(issue!=null){message(a,issue);return;}
        new AlertDialog.Builder(a).setTitle("局部自主补图")
            .setMessage((create ? "将从当前车位建立新混合图。" : "将在当前人工地图上继续补图。")+"确认当前车身中心周围 40 cm 净空（包括车尾），平整地面、保持目视监护。中心活动半径 50 cm，120 秒总预算，优先观测未知区域和待核实障碍，沿用主分支 5 cm 近障保护。缺失回波跳过，不单独终止任务。返程受阻时可能需人工取回。")
            .setNegativeButton("取消",null).setPositiveButton("确认并开始",(x,y)->{
                String currentIssue=readinessIssue(a);
                if(currentIssue!=null){message(a,currentIssue);return;}
                if(a.hybrid!=h || (h!=null && h.open==create)){message(a,"会话状态已改变，请重新选择自主补图");return;}
                if(create) a.hybrid=newSession(a);
                a.halt("准备局部补图");a.hybrid.start(a.last,SystemClock.elapsedRealtime(),a.taskId,a.activePwm());
                a.pilot.status=a.hybrid.status;a.note("HYBRID","start local mission");a.render();
            }).show();
    }
    static void show(MainActivity a){
        if(a.hybrid==null){message(a,"暂无混合地图");return;}
        HybridSonar session = a.hybrid;
        ImageView image = new ImageView(a);
        image.setAdjustViewBounds(true);
        image.setScaleType(ImageView.ScaleType.FIT_CENTER);
        image.setContentDescription("实时混合概率地图");
        LinearLayout body = new LinearLayout(a);
        body.setOrientation(LinearLayout.VERTICAL);
        body.setPadding(a.dp(16),0,a.dp(16),0);
        body.addView(image,new LinearLayout.LayoutParams(-1,a.dp(280)));
        TextView caption = new TextView(a);
        body.addView(caption);
        AlertDialog dialog = new AlertDialog.Builder(a).setTitle("混合地图").setView(body)
            .setPositiveButton("返回主屏",null).create();
        Runnable redraw = new Runnable() {
            public void run() {
                if (!dialog.isShowing()) return;
                image.setImageBitmap(bitmap(session));
                String progress = session.map.views()==0 && session.open
                    ? "等待第一帧有效回波 · 请停稳约 4 秒" : session.summary();
                caption.setText(progress+"\n5 cm/格 · 蓝圈 起点 · 灰 未知 · 白 空闲 · 红 障碍 · 绿 轨迹");
                if (session.open) image.postDelayed(this,1000);
            }
        };
        dialog.setOnDismissListener(d -> image.removeCallbacks(redraw));
        dialog.show();
        redraw.run();
    }

    private static Bitmap bitmap(HybridSonar session) {
        Mapping.Result r=session.map.snapshot();int n=Mapping.SIZE;
        int[] colors = new int[n*n];
        Bitmap b=Bitmap.createBitmap(n,n,Bitmap.Config.ARGB_8888);
        for(int j=0;j<n;j++)for(int i=0;i<n;i++){
            double p=r.probability[j*n+i];
            colors[(n-1-j)*n+i] = p>=Mapping.OCC?0xffb64235:p<=Mapping.FREE?0xfff6f8f5:
                p>.5?0xffe4bb77:0xffa7adb2;
        }
        b.setPixels(colors,0,n,0,0,n,n);
        Canvas canvas=new Canvas(b);Paint paint=new Paint();paint.setColor(0xff167c4a);paint.setStrokeWidth(1.2f);
        for(int i=1;i<r.track.length;i++){
            double[] p=r.track[i-1],q=r.track[i];
            canvas.drawLine((float)((p[0]-r.origin[0])/Mapping.CELL),(float)(n-1-(p[1]-r.origin[1])/Mapping.CELL),
                (float)((q[0]-r.origin[0])/Mapping.CELL),(float)(n-1-(q[1]-r.origin[1])/Mapping.CELL),paint);
        }
        paint.setColor(0xff1e4a96);
        paint.setStyle(Paint.Style.STROKE);
        canvas.drawCircle((float)(-r.origin[0]/Mapping.CELL),
            (float)(n-1+r.origin[1]/Mapping.CELL),2,paint);
        paint.setStyle(Paint.Style.FILL);
        if(session.home!=null){
            double[] p=session.home;paint.setColor(0xff1e4a96);
            canvas.drawCircle((float)((p[0]-r.origin[0])/Mapping.CELL),(float)(n-1-(p[1]-r.origin[1])/Mapping.CELL),2,paint);
        }
        return b;
    }
    static void write(MainActivity a,Uri uri){
        if(a.hybrid==null){message(a,"会话已丢失，无法导出");return;}
        final Mapping.Result r=a.hybrid.map.snapshot();
        new Thread(()->{
            try(OutputStream os=a.getContentResolver().openOutputStream(uri,"wt")){
                if(os==null)throw new IOException("output");
                PrintWriter out=new PrintWriter(new OutputStreamWriter(os,java.nio.charset.StandardCharsets.UTF_8));
                out.println("x_m,y_m,probability,seen,occupancy");
                for(int j=0;j<Mapping.SIZE;j++)for(int i=0;i<Mapping.SIZE;i++){
                    int k=j*Mapping.SIZE+i;
                    out.printf(Locale.ROOT,"%.4f,%.4f,%.7f,%d,%d%n",r.origin[0]+(i+.5)*Mapping.CELL,
                        r.origin[1]+(j+.5)*Mapping.CELL,r.probability[k],r.seen[k]?1:0,r.occupancy(i,j));
                }
                out.flush();if(out.checkError())throw new IOException("write");
                a.ui.post(()->message(a,"混合概率地图已导出"));
            }catch(IOException ex){a.ui.post(()->message(a,"导出失败"));}
        },"hybrid-export").start();
    }
}
