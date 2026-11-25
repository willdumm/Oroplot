#!/usr/bin/env bash
# Aggregate an autocp-probe CSV per edge source.
f=$1
for src in photo oracle; do
  awk -F, -v src=$src 'NR>1 && $6==src {
    n++; if ($7>0) have++; pts+=$7; okr+=$8; ok3+=$9; det+=$13; rs+=($17=="true"); ss+=($21=="true"); st+=($22=="true");
    rh[n]=$14; sh[n]=$18; ry[n]=($16<0?-$16:$16); sy[n]=($20<0?-$20:$20);
    if ($14 < $18 - 1) win++; if ($14 > $18 + 1) lose++;
  } function med(a, m,  i,j,t,b){ for(i=1;i<=m;i++) b[i]=a[i]; for(i=1;i<=m;i++) for(j=i+1;j<=m;j++) if (b[j]<b[i]) {t=b[i];b[i]=b[j];b[j]=t}; return b[int((m+1)/2)] }
  function p90(a, m,  i,j,t,b){ for(i=1;i<=m;i++) b[i]=a[i]; for(i=1;i<=m;i++) for(j=i+1;j<=m;j++) if (b[j]<b[i]) {t=b[i];b[i]=b[j];b[j]=t}; return b[int(0.9*m+0.5)] }
  END { if (n == 0) exit; printf "%-6s n %d | with pts %d | pts/case %.1f | inl<5px %.0f%% | inl<20m %.0f%% | det %.0f ms | success ref %d sky %d start %d | horiz med ref %.0f sky %.0f, p90 ref %.0f sky %.0f | yaw med ref %.2f sky %.2f | ref better %d worse %d\n",
     src, n, have, pts/n, 100*okr/(pts>0?pts:1), 100*ok3/(pts>0?pts:1), det/n, rs, ss, st, med(rh,n), med(sh,n), p90(rh,n), p90(sh,n), med(ry,n), med(sy,n), win, lose }' "$f"
done
