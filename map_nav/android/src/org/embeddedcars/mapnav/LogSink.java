package org.embeddedcars.mapnav;
import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.*;
import java.util.concurrent.atomic.AtomicLong;
/** Bounded nonblocking producer, batched file writes, gap records and export
 * barrier. Based on patrol/DriveLog; rotation retains at most two ~5 MiB files. */
class LogSink implements AutoCloseable {
 private final ArrayBlockingQueue<Object> queue=new ArrayBlockingQueue<>(2048);
 private final AtomicLong lost=new AtomicLong(),unreported=new AtomicLong();
 private volatile boolean open=true,diskError;
 final Thread worker;
 private final File file,previous;
 private final Object diskLock=new Object();
 LogSink(File target){file=target;previous=new File(target.getParentFile(),"map_nav.previous.tsv");worker=new Thread(this::drain,"map-nav-log");worker.setDaemon(true);worker.start();}
 void offer(String line){if(!open||!queue.offer(System.currentTimeMillis()+"\t"+line.replace('\n',' ').replace('\r',' ')+"\n"))loss(1);}
 long dropped(){return lost.get();}
 private void loss(long n){lost.addAndGet(n);unreported.addAndGet(n);}
 void write(String text)throws IOException{
  synchronized(diskLock){
   if(file.length()>5*1024*1024){if(previous.exists()&&!previous.delete())throw new IOException("log rotation");if(!file.renameTo(previous))throw new IOException("log rename");}
   try(OutputStream out=new FileOutputStream(file,true)){out.write(text.getBytes(StandardCharsets.UTF_8));}
  }
 }
 private void drain(){
  while(open||!queue.isEmpty())try{
   Object item=queue.poll(250,TimeUnit.MILLISECONDS);if(item==null)continue;
   long missing=unreported.getAndSet(0);StringBuilder batch=new StringBuilder();int rows=0;
   if(missing>0)batch.append("#GAP\t").append(missing).append('\n');
   while(item instanceof String){batch.append((String)item);rows++;if(rows>=64){item=null;break;}item=queue.poll();}
   try{if(batch.length()>0)write(batch.toString());diskError=false;}
   catch(IOException ex){diskError=true;unreported.addAndGet(missing);loss(rows);}
   if(item instanceof CountDownLatch)((CountDownLatch)item).countDown();
  }catch(InterruptedException ex){Thread.currentThread().interrupt();return;}
 }
 void export(OutputStream out)throws IOException{
  CountDownLatch barrier=new CountDownLatch(1);
  try{if(!open||!queue.offer(barrier,5,TimeUnit.SECONDS)||!barrier.await(5,TimeUnit.SECONDS))throw new IOException("日志尚未写完，请稍后重试");}
  catch(InterruptedException ex){Thread.currentThread().interrupt();throw new IOException(ex);}
  if(diskError)throw new IOException("本地存储异常");
  synchronized(diskLock){
   byte[] b=new byte[8192];
   for(File f:new File[]{previous,file})if(f.exists())try(InputStream in=new FileInputStream(f)){
    int n;while((n=in.read(b))>=0)out.write(b,0,n);
   }
  }
 }
 @Override public void close(){open=false;}
}
