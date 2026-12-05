package org.embeddedcars.mapnav;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.net.Uri;
import android.os.Bundle;
import android.view.View;
import android.view.WindowManager;
import android.widget.*;
import java.io.*;
import java.net.*;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;

/** Minimal, offline known-map console. A foreground session is required.
 * No API key, cloud service, automatic task resume, or simulation truth input.
 */
public final class NavActivity extends Activity {
 private static final int OPEN_MAP=100,EXPORT_LOG=101;
 private EditText address,sx,sy,sa,gx,gy;
 private TextView status,mapLabel;
 private MapView drawing;
 private volatile NavMap map;
 private volatile Wire latest;
 private volatile Navigator navigator;
 private volatile boolean running;
 private volatile Socket socket;
 private volatile ServerSocket server;
 private Thread io;
 private LogSink log;
 private final AtomicBoolean stop=new AtomicBoolean();
 private final AtomicReference<double[]> start=new AtomicReference<>();
 private static final String[] STATES={"待命","准备","直行","转向","停稳","扫描","完成","等待回波","遇障","故障"};
 @Override public void onCreate(Bundle state){
  super.onCreate(state);getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
  log=new LogSink(new File(getFilesDir(),"map_nav.tsv"));
  LinearLayout panel=new LinearLayout(this);panel.setOrientation(LinearLayout.VERTICAL);panel.setPadding(20,32,20,20);
  ScrollView scroll=new ScrollView(this);scroll.addView(panel);setContentView(scroll);
  TextView title=new TextView(this);title.setText("已知地图导航 · Map Nav 0.1");title.setTextSize(22);panel.addView(title);
  TextView warning=new TextView(this);warning.setText("首次使用先架空验证停车。需 map_nav N 协议固件；旧 Patrol 固件不兼容。地图单位 mm，朝向为逆时针度。");panel.addView(warning);
  mapLabel=new TextView(this);mapLabel.setText("尚未导入 .nav 地图");panel.addView(mapLabel);
  button(panel,"导入已有地图",()->{stopSession();Intent i=new Intent(Intent.ACTION_OPEN_DOCUMENT);i.setType("*/*");i.addCategory(Intent.CATEGORY_OPENABLE);startActivityForResult(i,OPEN_MAP);});
  address=field(panel,"小车地址 / 端口","192.168.4.1:7070");
  LinearLayout conn=new LinearLayout(this);panel.addView(conn);
  button(conn,"连接小车热点",()->connect(false));button(conn,"等待小车连接",()->connect(true));
  sx=field(panel,"起点 X (mm)","650");sy=field(panel,"起点 Y (mm)","650");sa=field(panel,"起点车头朝向 (度)","0");
  gx=field(panel,"目标 X (mm)","3450");gy=field(panel,"目标 Y (mm)","3450");
  button(panel,"从标定起点开始导航",()->{
   try{
    if(map==null||!running||latest==null)throw new IllegalArgumentException("先导入地图并连接小车");
    if(navigator!=null&&!navigator.finished&&!navigator.failed)throw new IllegalArgumentException("先停车，再启动新任务");
    double[] p={number(sx),number(sy),Math.toRadians(number(sa)),number(gx),number(gy)};
    new Navigator(map,p[0],p[1],p[2],p[3],p[4]);start.set(p);stop.set(false);
   }catch(RuntimeException ex){message(ex.getMessage());}
  });
  Button halt=button(panel,"停车 / 撤销任务",()->{stop.set(true);start.set(null);message("已请求停车；硬件 SW1 可独立急停");});halt.setTextColor(Color.RED);
  status=new TextView(this);status.setText("未连接");panel.addView(status);
  drawing=new MapView();panel.addView(drawing,new LinearLayout.LayoutParams(-1,520));
  button(panel,"导出本次日志",()->{stopSession();Intent i=new Intent(Intent.ACTION_CREATE_DOCUMENT);i.setType("text/tab-separated-values");i.putExtra(Intent.EXTRA_TITLE,"map-nav.tsv");startActivityForResult(i,EXPORT_LOG);});
 }
 private EditText field(LinearLayout p,String label,String value){TextView t=new TextView(this);t.setText(label);p.addView(t);EditText e=new EditText(this);e.setText(value);e.setSingleLine();p.addView(e);return e;}
 private Button button(LinearLayout p,String text,Runnable action){Button b=new Button(this);b.setText(text);b.setOnClickListener(v->action.run());p.addView(b);return b;}
 private static double number(EditText e){double x=Double.parseDouble(e.getText().toString().trim());if(!Double.isFinite(x)||Math.abs(x)>1e6)throw new IllegalArgumentException("坐标或朝向范围错误");return x;}
 private void message(String text){runOnUiThread(()->{if(status!=null)status.setText(text);});}
 private void connect(boolean listen){
  if(running || (io!=null && io.isAlive())){message("已有连接或旧连接正在结束，请待其停止后重连");return;}
  String endpoint=address.getText().toString().trim();
  final String host;final int port;
  try{int k=endpoint.lastIndexOf(':');host=k>=0?endpoint.substring(0,k):endpoint;port=k>=0?Integer.parseInt(endpoint.substring(k+1)):7070;
   if(host.isEmpty()||port<1||port>65535)throw new IllegalArgumentException();
  }catch(RuntimeException ex){message("地址格式应为 IP:端口");return;}
  running=true;stop.set(true);start.set(null);navigator=null;latest=null;
  io=new Thread(()->session(host,port,listen),"map-nav-link");io.start();
 }
 private static String line(InputStream in)throws IOException{
  ByteArrayOutputStream b=new ByteArrayOutputStream();
  while(b.size()<896){int x=in.read();if(x<0)throw new EOFException("连接关闭");if(x=='\n')return b.toString("US-ASCII");if(x<32||x>126)throw new IOException("遥测含非法字节");b.write(x);}
  throw new IOException("遥测超长");
 }
 private void session(String host,int port,boolean listen){
  OutputStream out=null;int seq=0;String command="S";long lastBoard=-1;
  try{
   if(listen){
    server=new ServerSocket();server.setReuseAddress(true);server.bind(new InetSocketAddress(7071));server.setSoTimeout(500);
    message("等待热点版小车连接手机 TCP 7071");
    while(running&&socket==null){try{socket=server.accept();}catch(SocketTimeoutException ex){/* bounded cancellation check */}}
   }else{socket=new Socket();socket.connect(new InetSocketAddress(host,port),3000);}
   if(!running||socket==null)return;
   socket.setSoTimeout(450);socket.setTcpNoDelay(true);out=socket.getOutputStream();InputStream in=socket.getInputStream();
   while(running){
    long began=System.nanoTime();
    if(stop.getAndSet(false)){if(navigator!=null)navigator.stop("用户停车");navigator=null;command="S";}
    double[] p=start.getAndSet(null);if(p!=null){navigator=new Navigator(map,p[0],p[1],p[2],p[3],p[4]);command="S";}
    String request=seq+" N "+command+"\n";out.write(request.getBytes(StandardCharsets.US_ASCII));out.flush();
    String response=line(in);Wire f=new Wire(response,seq);
    if(lastBoard>=0&&Wire.age(f.now,lastBoard)>5000)throw new IOException("开发板时钟跳变/复位，需要重新设置初始位姿");lastBoard=f.now;
    latest=f;Navigator n=navigator;
    command=n==null?"S":n.step(f);
    log.offer(request.trim()+"\t"+response+"\t"+(n==null?"manual-stop":n.status));
    final String description=String.format(Locale.ROOT,"%s · IMU %s · L/R PWM %d/%d\n%s\n车端最大控制间隔 %d ms，最大循环 %d µs；日志缺失 %d",
      STATES[f.state],f.imuReady?"就绪":"等待",f.pwmL,f.pwmR,n==null?"已连接，保持停车":n.status,f.maxTick,f.maxLoopUs,log.dropped());
    runOnUiThread(()->{status.setText(description);drawing.invalidate();});
    seq=(seq+1)&65535;
    long remaining=100-(System.nanoTime()-began)/1000000;
    if(remaining>0)Thread.sleep(remaining);
   }
  }catch(Exception ex){message("已停止控制："+ex.getMessage()+"。通信失效时车端由 650 ms 续约保护停车。");log.offer("ERROR\t"+ex);}
  finally{
   if(navigator!=null)navigator.stop("连接结束");
   if(out!=null)try{out.write((seq+" N S\n").getBytes(StandardCharsets.US_ASCII));out.flush();}catch(IOException ignored){}
   try{if(socket!=null)socket.close();}catch(IOException ignored){}socket=null;
   try{if(server!=null)server.close();}catch(IOException ignored){}server=null;
   running=false;latest=null;
  }
 }
 private void stopSession(){running=false;stop.set(true);start.set(null);try{if(server!=null)server.close();}catch(IOException ignored){}}
 @Override protected void onPause(){stopSession();super.onPause();}
 @Override protected void onDestroy(){stopSession();log.close();super.onDestroy();}
 @Override protected void onActivityResult(int request,int result,Intent data){
  super.onActivityResult(request,result,data);if(result!=RESULT_OK||data==null||data.getData()==null)return;Uri uri=data.getData();
  new Thread(()->{
   try{
    if(request==OPEN_MAP){
     try(InputStream in=getContentResolver().openInputStream(uri)){
      if(in==null)throw new IOException("无法打开地图");NavMap loaded=NavMap.read(new InputStreamReader(new LimitedInput(in,4*1024*1024),StandardCharsets.UTF_8));
      map=loaded;runOnUiThread(()->{mapLabel.setText("地图 "+loaded.width+" × "+loaded.height+"，格长 "+loaded.cell+" mm\n"+loaded.identity);drawing.invalidate();});
     }
    }else if(request==EXPORT_LOG){
     try(OutputStream out=getContentResolver().openOutputStream(uri)){
      if(out==null)throw new IOException("无法写入文件");log.export(out);
     }message("日志已导出；导出期间控制会话已停止");
    }
   }catch(Exception ex){message("文件操作失败："+ex.getMessage());}
  },"map-nav-file").start();
 }
 private static final class LimitedInput extends FilterInputStream {
  private int remaining;LimitedInput(InputStream in,int limit){super(in);remaining=limit;}
  @Override public int read()throws IOException{if(remaining<=0)throw new IOException("地图超过 4 MiB");int c=super.read();if(c>=0)remaining--;return c;}
  @Override public int read(byte[] b,int off,int len)throws IOException{if(remaining<=0)throw new IOException("地图超过 4 MiB");int n=super.read(b,off,Math.min(len,remaining));if(n>0)remaining-=n;return n;}
 }
 private final class MapView extends View {
  private final Paint paint=new Paint(Paint.ANTI_ALIAS_FLAG);
  MapView(){super(NavActivity.this);}
  @Override protected void onDraw(Canvas canvas){
   super.onDraw(canvas);NavMap m=map;if(m==null)return;
   float scale=Math.min(getWidth()/(float)(m.width*m.cell),getHeight()/(float)(m.height*m.cell));
   for(int iy=0;iy<m.height;iy++)for(int ix=0;ix<m.width;ix++){
    byte b=m.cells[iy*m.width+ix];paint.setColor(b==0?Color.WHITE:b==1?Color.DKGRAY:Color.LTGRAY);
    canvas.drawRect(ix*m.cell*scale,(m.height-iy-1)*m.cell*scale,(ix+1)*m.cell*scale,(m.height-iy)*m.cell*scale,paint);
   }
   Navigator n=navigator;if(n!=null){
    float px=(float)((n.x-m.x0)*scale),py=(float)((m.y0+m.height*m.cell-n.y)*scale);
    paint.setColor(Color.BLUE);canvas.drawCircle(px,py,(float)(m.radius*scale),paint);paint.setStrokeWidth(3);
    canvas.drawLine(px,py,px+(float)(200*scale*Math.cos(n.heading)),py-(float)(200*scale*Math.sin(n.heading)),paint);
   }
  }
 }
}
