import csv,sys,statistics as st
with open(sys.argv[1]) as f: rows=list(csv.DictReader(f))
print('variant,profile,n,manual_f1,stationary_f1,hybrid_f1,stationary_frames,hybrid_frames,stationary_certain,hybrid_certain,max_radius_mean_mm,return_mean_mm,return_max_mm,yaw_mean_deg,yaw_max_deg,true_return_success,est_return_success,contacts,mean_seconds')
for v in range(6):
 for profile in ('nominal','stress'):
  r=[x for x in rows if int(x['variant'])==v and x['profile']==profile]
  m=lambda k:st.mean(float(x[k]) for x in r)
  mx=lambda k:max(float(x[k]) for x in r)
  success=sum(float(x['return_mm'])<=30 and float(x['return_deg'])<=3 for x in r)
  print(','.join(str(x) for x in [v,profile,len(r),*[round(m(k),4) for k in ['manual_f1','static_f1','hybrid_f1','static_frames','hybrid_frames','static_certain','hybrid_certain','max_radius_mm','return_mm']],round(mx('return_mm'),3),round(m('return_deg'),3),round(mx('return_deg'),3),success,sum(x['estimated_returned']=='true' for x in r),sum(int(x['contacts']) for x in r),round(m('seconds'),2)]))
