"""Signed grayscale edges of straight, dark tape on the current image.

Input is the same 39 horizontal profiles as the main detector. Nothing
is learned from the floor or saved between runs. All x values are pixels.
"""
import numpy as np


def opening(raw):
    """Suppress bright specks up to eight pixels wide along a row."""
    def sliding(z,op):
        a=np.pad(z,((0,0),(4,4)),mode='edge')
        b=a[:,:z.shape[1]].copy()
        for d in range(1,9):
            op(b,a[:,d:d+z.shape[1]],out=b)
        return b
    return sliding(sliding(raw,np.minimum),np.maximum)


def central_stripe(profiles,pair=None,info=None):
    # An additional continuous, tape-width dark stripe down the middle
    # can be missed by the inexpensive threshold detector on a dark floor.
    # Check its thickness before treating a thin tile joint as a rival.
    a=opening(np.asarray(profiles,dtype=np.float32)[:,200:440])
    mid=a[:,18:-18]
    shoulders=np.minimum(a[:,:-36],a[:,36:])
    core=np.maximum(mid,np.maximum(a[:,13:-23],a[:,23:-13]))
    hits=shoulders-core>=np.maximum(9.,.115*shoulders)
    if np.max(hits.sum(axis=0))<15:
        return False
    # The upper image may show the adjacent lane, or objects beyond the
    # tape. Only a well-supported pair around the optical axis can overrule
    # the full-image test. Use actual lower rows, not an extrapolated pose.
    if pair is None or pair.sparse:
        return True
    near=[(y,l,r) for y,l,r in pair.points if y>=72 and l+28<319.5<r-28]
    if len(near)<10 or near[-1][0]<86 or near[-1][0]-near[0][0]<11:
        return True
    y,l,r=np.asarray(near).T
    # Test all lower scan levels, including gaps between measured rows.
    # Count distinct heights, not pixels. A strip on a boundary or outside
    # the pair is never a third stripe inside the lane.
    levels=np.arange(72,91)
    x=np.arange(hits.shape[1])+218
    inside=((x>np.interp(levels,y,l)[:,None]+20)&
            (x<np.interp(levels,y,r)[:,None]-20))
    internal=hits[levels-52]&inside
    # Allow a few pixels of slope and position jitter in the near field.
    support=np.pad(internal,((0,0),(3,3)))
    support=np.logical_or.reduce([support[:,i:i+len(x)] for i in range(7)])
    if support.sum(axis=0).max()>=5:
        return True
    if info is not None:
        info['remote_stripe']=True
    return False


def marks(profiles,top=52,*,perspective=False):
    # Suppress isolated highlights. A stripe has a negative gradient at
    # its left boundary and a positive one on its right. A lamp has the
    # opposite polarity. Integrate across four pixels for each gradient.
    raw=np.minimum(np.asarray(profiles,dtype=np.float32),248.)
    # One-dimensional opening fills narrow bright interruptions inside a
    # dark stripe without closing large gaps across the floor.
    v=opening(raw)
    sums=np.empty((len(v),641),dtype=np.float32)
    sums[:,0]=0
    np.cumsum(v,axis=1,out=sums[:,1:])
    g=np.zeros_like(v)
    g[:,4:637]=(sums[:,8:]-2*sums[:,4:-4]+sums[:,:-8])*.25
    a=g[:,9:-9]
    low=(a<=-4.5) & (a<g[:,8:-10]) & (a<=g[:,10:-8])
    high=(a>=4.5) & (a>g[:,8:-10]) & (a>=g[:,10:-8])
    # Use a padded row stride to prevent pairing across the image border.
    down=np.flatnonzero(low)
    up=np.flatnonzero(high)
    if not len(down) or not len(up):
        return []
    stride=low.shape[1]
    lo=np.searchsorted(up,down+(7 if perspective else 9))
    hi=np.searchsorted(up,down+37)
    count=hi-lo
    # Bound work on extreme textures.
    if count.sum()>4500:
        return []
    ix=np.repeat(np.arange(len(down)),count)
    left=down[ix]
    right=up[lo[ix]+np.arange(len(ix))-np.repeat(np.cumsum(count)-count,count)]
    row=left//stride
    l=left%stride+9
    r=right%stride+9
    width=r-l
    # Discard cross-row pairs before indexing the integration window.
    valid=row==right//stride
    row,l,r,width=(x[valid] for x in (row,l,r,width))
    before=(sums[row,l-1]-sums[row,l-9])/8
    after=(sums[row,r+9]-sums[row,r+1])/8
    # Interpolate a slowly changing floor across the tape. Bound the
    # influence of a reflection next to one of its edges.
    floor=np.minimum(before,after)+np.minimum(5.,abs(after-before)*.5)
    core=(sums[row,r-2]-sums[row,l+2])/(width-4)
    depth=floor-core
    strength=np.minimum(-g[row,l],g[row,r])
    # Require dark material between *both* edges, with local contrast.
    # Avoid pairing a bright patch on each side of an ordinary floor.
    # A well-lit dark strip can itself exceed 175. Require strong local
    # contrast on BOTH sides and keep saturated specular patches out.
    bright=(core>=175.) & (core<=230.) & (np.maximum(before,after)<247.) & (depth>=.085*floor)
    ok=(depth>=np.maximum(6.,.066*floor)) & ((core<175.) | bright) & (strength>=.24*depth)
    # A thin joint next to a reflection should not become a wide tape
    # after opening. Verify both inner shoulders on the unmodified scan.
    def shoulder(x):
        return (raw[row,x-1]+raw[row,x]+raw[row,x+1])/3
    ok &= (shoulder(l+3)<=before-2.5)&(shoulder(r-4)<=after-2.5)
    # A narrow apparent width is credible in the far part of the image.
    if perspective:
        ok &= (width>=9) | ((row+top<=69) & (depth>=9) & (strength>=6))
    score=np.minimum(depth,1.5*strength)
    order=np.flatnonzero(ok)
    order=order[np.argsort(-score[order])]
    groups=[[] for _ in range(len(v))]
    for i in order:
        group=groups[row[i]]
        x=float((l[i]+r[i]-1)*.5)
        if len(group)<6 and all(abs(x-q[1])>11 for q in group):
            group.append((int(row[i])+top,x,int(width[i]),float(score[i])))
    return [q for group in groups for q in group]


def line(points,sign):
    """Vote for a long, well-supported tape with the expected slope.

    Peaks on a single row are separated by >11 px, so +/-4.5 px counts
    each level at most once. Two similarly good, distinct tracks veto it.
    """
    if len(points)<7:
        return {}
    y,x,w,s=np.asarray(points,dtype=np.float32).T
    i,j=np.nonzero(y[:,None]-y[None,:]>=7)
    k=(x[i]-x[j])/(y[i]-y[j])
    valid=(k*sign>=1.7)&(k*sign<=12.)
    if not valid.any():
        return {}
    i,k=i[valid],k[valid]
    if len(k)>320:
        sel=np.linspace(0,len(k)-1,320,dtype=int)
        i,k=i[sel],k[sel]
    b=x[i]-k*(y[i]-82)
    residual=abs(b[:,None]+k[:,None]*(y-82)-x)
    match=residual<=4.5
    # Reward measured length and continuity more than brightness.
    span=np.max(np.where(match,y,0),axis=1)-np.min(np.where(match,y,100),axis=1)
    score=((1.0-.05*residual+.12*np.minimum(s/25,1))*match).sum(axis=1)+.14*span
    best=int(score.argmax())
    if match[best].sum()<7:
        return {}
    rival=(abs(b-b[best])+8*abs(k-k[best])>19)&(score>=.82*score[best])
    if rival.any():
        return {}
    keep=match[best]
    for _ in range(2):
        dy=y[keep]-y[keep].mean()
        slope=(dy@x[keep])/(dy@dy)
        err=abs(x-x[keep].mean()-slope*(y-y[keep].mean()))
        keep=err<=4.5
        if keep.sum()<7:
            return {}
    return {p[0]:p[1:] for p,good in zip(points,keep) if good}


def paired(profiles,support=None,top=52,*,perspective=False):
    candidates=marks(profiles,top,perspective=perspective)
    left=line([p for p in candidates if p[1]<319.5],-1)
    right=line([p for p in candidates if p[1]>319.5],1)
    if not left or not right:
        return []
    interior=[]
    for y,x,w,s in candidates:
        if y in left and y in right:
            l,wl,sl=left[y]
            r,wr,sr=right[y]
            if l+26<x<r-26 and w>=.64*min(wl,wr) and s>=.45*min(sl,sr):
                interior.append((y,x))
    common=sorted(left.keys() & right.keys())
    # A persistent third stripe means the intended lane is ambiguous.
    # Reflected lights and textured floor also make isolated marks. Veto
    # a coherent third line (including a vertical one), not a point cloud.
    threshold=max(5,.50*len(common))
    if len(interior)>=threshold:
        y,x=np.asarray(interior,dtype=np.float32).T
        i,j=np.nonzero(y[:,None]-y[None,:]>=6)
        k=(x[i]-x[j])/(y[i]-y[j])
        good=abs(k)<=12.
        i,k=i[good],k[good]
        if len(i)>512:
            take=np.linspace(0,len(i)-1,512,dtype=int)
            i,k=i[take],k[take]
        d=abs((x-x[i,None])-k[:,None]*(y-y[i,None]))
        if np.any((d<=4.5).sum(axis=1)>=threshold):
            return []
    rows=[]
    for y in common:
        l,wl,_=left[y]
        r,wr,_=right[y]
        if (min(wl,wr)>=.54*max(wl,wr)
                and 167<r-l<608 and max(wl,wr)<.12*(r-l)):
            rows.append((y,l,r))
    # A remote isolated dot cannot extend the visible length of a tape.
    while len(rows)>1 and rows[1][0]-rows[0][0]>6:
        rows.pop(0)
    while len(rows)>1 and rows[-1][0]-rows[-2][0]>6:
        rows.pop()
    if support is not None:
        support.extend((left,right))
    return rows


def staggered(support,rows):
    """Fit each visible tape over its own length when glare alternates.

    Keep actual common rows for the history and debug image. Compare
    positions at a shared depth strictly within both observed segments.
    """
    if len(rows)<5 or len(support)!=2 or sum(map(len,support))<24:
        return None
    fits=[]
    errors=[]
    for side in support:
        y=np.asarray(list(side),dtype=float)
        if len(y)<10 or np.ptp(y)<14 or len(set(y//2))<7:
            return None
        x=np.asarray([q[0] for q in side.values()])
        dy=y-y.mean()
        slope=dy@x/(dy@dy)
        errors.append(np.sqrt(np.mean((x-x.mean()-slope*dy)**2)))
        fits.append((slope,x.mean()-slope*y.mean(),y.min(),y.max()))
    # A strongly oblique view can put one boundary near the sensor edge.
    # Only tolerate extra pixel scatter if the other side is well measured.
    if max(errors)>1.65 and (max(errors)>2.1 or not any(
            err<=1.1 and len(side)>=17 for err,side in zip(errors,support))):
        return None
    (dl,bl,yl,hl),(dr,br,yr,hr)=fits
    top,bottom=max(yl,yr),min(hl,hr)
    if bottom-top<12 or not (4.5<dr-dl<18 and min(-dl,dr)>.22*(dr-dl)):
        return None
    level=(top+bottom)*.5
    left,right=bl+dl*level,br+dr*level
    if not 260<right-left<560:
        return None
    if any(max(abs(l-bl-dl*y),abs(r-br-dr*y))>5 for y,l,r in rows):
        return None
    return left,right,dl,dr
