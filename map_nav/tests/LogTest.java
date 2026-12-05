package org.embeddedcars.mapnav;
import java.io.*;
import java.nio.file.*;
import java.util.concurrent.*;
public final class LogTest{
 public static void main(String[] args)throws Exception{
  File dir=Files.createTempDirectory("map-nav-log-test").toFile();
  CountDownLatch entered=new CountDownLatch(1),release=new CountDownLatch(1);
  LogSink log=new LogSink(new File(dir,"map_nav.tsv")){
   @Override void write(String s)throws IOException{
    entered.countDown();try{if(!release.await(3,TimeUnit.SECONDS))throw new IOException("blocked disk");}catch(InterruptedException ex){throw new IOException(ex);}super.write(s);
   }
  };
  log.offer("first");assert entered.await(2,TimeUnit.SECONDS);
  for(int i=0;i<20000;i++)log.offer("sensor "+i);
  assert log.dropped()>0;release.countDown();
  ByteArrayOutputStream out=new ByteArrayOutputStream();log.export(out);
  String text=out.toString("UTF-8");assert text.contains("#GAP")&&text.contains("first");
  log.close();log.worker.join(2000);assert !log.worker.isAlive();
  for(File f:dir.listFiles())assert f.delete();assert dir.delete();
  System.out.println("bounded logging under stalled disk and export barrier passed");
 }
}
