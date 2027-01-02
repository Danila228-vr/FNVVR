// One eye at a time. View space has positive Z forward and Y up.
sampler2D sceneZ : register(s0);
sampler2D field : register(s1);
float4 ray : register(c0);       // left, top, right-left, bottom-top
float4 projection : register(c1); // depth = x + y / z, clear value, cell pitch
float4 pixel : register(c2);     // reciprocal eye size and AO size
sampler3D occupancy : register(s2);
sampler3D coarseField : register(s6);
float4 coarseEye : register(c23); // cells, reciprocal pitch (0 if disabled)
float4 coarseScale : register(c24); // reciprocal side, fine blend end, tangent UV stride
float4 eyeCell : register(c4); // camera in grid cells, reciprocal side
// w lanes carry depth tolerance, AO pixel size and eye pixel size per unit Z.
float4 worldX : register(c5);
float4 worldY : register(c6);
float4 worldZ : register(c7);
float4 aoFade : register(c8); // start, end, strength
float4 eyeOffset : register(c9);  // world offset from stereo midpoint
float4 axis : register(c3);      // bilateral filter direction in UV

#ifndef DIRECTIONS
#define DIRECTIONS 6

#endif

float depthAt(float2 uv) {
    float z = tex2Dlod(sceneZ, float4(uv, 0, 0)).r;
    return z == projection.z ? 0.0 : abs(projection.y) / max(abs(z - projection.x), 1e-10);
}

float3 positionAt(float2 uv) {
    return float3(ray.xy + uv * ray.zw, 1) * depthAt(uv);
}

// Use the shorter derivative across a silhouette to keep normals on the surface.
float3 tangentAt(float2 uv, float3 p, float2 delta, out float jump) {
    float3 a = positionAt(uv + delta) - p;
    float3 b = p - positionAt(uv - delta);
    // Average similar slopes. At a depth discontinuity use only the
    // shorter side, without toggling sides on nearly equal lengths.
    float aa=dot(a,a), bb=dot(b,b);
    // Keep the longer side for detecting cutout silhouettes. The normal
    // alone uses the shorter side and cannot distinguish them from walls.
    jump=max(abs(a.z),abs(b.z));
    float t=saturate(0.5 + (bb-aa)/max(aa+bb,1e-12));
    return lerp(b,a,t);
}

float3 toWorld(float3 v) {
    return float3(dot(worldX.xyz,v),dot(worldY.xyz,v),dot(worldZ.xyz,v));
}

// A contact needs a continuous ramp towards the eye, not just a
// foreground silhouette. Reject a gap larger than the local footprint.
float contact(float3 d, float3 n, float span) {
    float d2 = dot(d,d);
    float above = saturate(dot(n,d) * rsqrt(max(d2,1e-7)) - 0.08);
    float connected = 1.0 - smoothstep(1.0,2.0,abs(d.z)/span);
    return above * connected;
}

float contacts(float2 uv, float3 p, float3 n, float footprint) {
    // Keep distinct inner/middle/outer samples at distance, including
    // reduced AO targets. Only the search radius grows, not the fade limit.
    float aoPixel = p.z*worldY.w;
    float span = max(max(6.0*footprint, 3.0*aoPixel), min(18.0+p.z*0.012, p.z*0.055));
    float2 stepUV = span / (p.z * abs(ray.zw));
    float sum = 0;
    // Compile-time rotation constants for each quality tier. Advance
    // before border rejection so clipped samples cannot repeat a direction.
    const float stepAngle = 6.28318530718/DIRECTIONS;
    float2 dir = float2(cos(.125*stepAngle),sin(.125*stepAngle));
    [loop] for (int k=0; k<DIRECTIONS; ++k) {
        float2 offset = stepUV*dir;
        dir = dir*cos(stepAngle) + float2(-dir.y,dir.x)*sin(stepAngle);
        float2 endUV = uv+offset;
        float2 border=min(endUV,1-endUV);
        if (any(border<=0)) continue;
        float coverage=smoothstep(0.0,0.3,min(border.x/stepUV.x,border.y/stepUV.y));
        float3 a = positionAt((floor((uv+offset*0.33)/pixel.xy)+0.5)*pixel.xy)-p;
        float3 b = positionAt((floor((uv+offset*0.67)/pixel.xy)+0.5)*pixel.xy)-p;
        float3 c = positionAt((floor(endUV/pixel.xy)+0.5)*pixel.xy)-p;
        // An abrupt jump followed by a plateau is a detached layer.
        float jump = max(abs(a.z),max(abs(b.z-a.z),abs(c.z-b.z)));
        float weight = 1.0 - smoothstep(0.42,0.82,jump/span);
        float inner = contact(a,n,span*0.33);
        float middle = contact(b,n,span*0.67);
        float outer = contact(c,n,span);
        // Keep rejecting foreground plateaus, but soften the transition
        // when a thin contact crosses the outer sample.
        float ramp = smoothstep(0.008,0.12,dot(n,c-b)/span);
        sum += coverage * weight * min(max(inner,middle),outer) * ramp;
    }
    return sum / DIRECTIONS;
}

float volumeAO(float3 cell, float3 n) {
    // A fixed world-space hemisphere keeps the directions independent
    // of headset rotation. Offset from the receiver to avoid self-shadow.
    float3 helper = abs(n.z)<0.95 ? float3(0,0,1) : float3(1,0,0);
    float3 u = normalize(cross(helper,n));
    float3 v = cross(n,u);
    float occ = 0;
    // Bring the innermost taps closer on upward-facing receivers so
    // feet, legs and narrow supports meet the floor in the near field.
    float floorWeight=smoothstep(0.55,0.95,n.z);
    float3 inner=cell+n*(1.40-0.48*floorWeight);
    float innerRadius=1.25-0.30*floorWeight;
    // Small items can be only one voxel tall. Subtract the receiver's
    // own interpolated layer so shortening the first tap leaves flats lit.
    float plane=tex3Dlod(occupancy,float4(inner*eyeCell.w,0)).r;
    [unroll] for (int i=0; i<DIRECTIONS; ++i) {
        float phi = (i+0.25)*(6.28318530718/DIRECTIONS);
        float3 across = cos(phi)*u + sin(phi)*v;
        float3 a = inner + across*innerRadius;
        float3 b = cell + n*2.35 + across*2.75;
        float3 c = cell + n*3.00 + across*4.0;
        float first = tex3Dlod(occupancy,float4(a*eyeCell.w,0)).r;
        float second = tex3Dlod(occupancy,float4(b*eyeCell.w,0)).r;
        float third = tex3Dlod(occupancy,float4(c*eyeCell.w,0)).r;
        occ += max(saturate(first-plane),max(0.7*second,0.42*third));
    }
    return occ / DIRECTIONS;
}

// Four short taps keep the distant kernel compact even at long draw distances.
float coarseAO(float3 world, float3 normal) {
    float3 cell = coarseEye.xyz + world*coarseEye.w;
    float support=tex3Dlod(coarseField,float4(cell*coarseScale.x,0)).r;
    [branch] if (support<=0.08) return 0;
    float3 helper = abs(normal.z)<0.95 ? float3(0,0,1) : float3(1,0,0);
    float3 u = normalize(cross(helper,normal));
    float3 v = cross(normal,u);
    float3 centre = (cell + normal*1.05)*coarseScale.x;
    float plane = tex3Dlod(coarseField,float4(centre,0)).r;
    u *= coarseScale.x;
    v *= coarseScale.x;
    float a = tex3Dlod(coarseField,float4(centre+u,0)).r;
    float b = tex3Dlod(coarseField,float4(centre-u,0)).r;
    float c = tex3Dlod(coarseField,float4(centre+v,0)).r;
    float d = tex3Dlod(coarseField,float4(centre-v,0)).r;
    // A coarse cell can span an entire bush. Only shade receivers
    // supported by solid geometry, not leaves suspended above the ground.
    float4 taps=saturate(float4(a,b,c,d)-plane);
    return dot(taps,float4(.25,.25,.25,.25))*smoothstep(0.08,0.44,support);
}

float4 WorldAO(float2 coord : TEXCOORD0) : COLOR0 {
    float2 uv = (floor(coord / pixel.xy) + 0.5) * pixel.xy;
    float3 p = positionAt(uv);
    float3 world = toWorld(p);
    float distanceToHead = length(world + eyeOffset.xyz);
    float stored = min(p.z, 65000.0);
    [branch] if (p.z <= 0 || distanceToHead >= aoFade.y)
        return float4(1,stored,0,1);

    float3 cell = eyeCell.xyz + world / projection.w;
    float3 edge = min(cell, rcp(eyeCell.w) - cell);
    float margin = min(edge.x,min(edge.y,edge.z));
    // Geometry mode has no screen contribution outside the volume.
    [branch] if (aoFade.w==1 && coarseEye.w==0 && margin<=6.0)
        return float4(1,stored,0,1);

    float2 stride = coarseScale.zw;
    float2 jumps;
    float3 dx = tangentAt(uv,p,float2(stride.x,0),jumps.x);
    float3 dy = tangentAt(uv,p,float2(0,stride.y),jumps.y);
    float3 n = cross(dx,dy);
    float n2 = dot(n,n);
    float footprint = p.z*worldZ.w;
    float limit = max(1.0,6.0*p.z*max(abs(ray.z)*stride.x,abs(ray.w)*stride.y));
    float extent2=max(dot(dx,dx),dot(dy,dy))/(limit*limit);
    [branch] if (n2 < 1e-14 || extent2 >= 1.0)
        return float4(1,stored,0,1);
    n *= (dot(n,p)>0 ? -1.0 : 1.0) * rsqrt(n2);

    float occ = 0;
    float continuity=1.0-smoothstep(1.0,2.0,max(jumps.x,jumps.y)/limit);
    // A disconnected sample along both axes is typically a cutout. Leave
    // one-sided corners alone so a wall still grounds nearby props.
    float connected=1.0-smoothstep(1.0,2.0,min(jumps.x,jumps.y)/limit);
    [branch] if (aoFade.w!=1 && connected>0) occ = contacts(uv,p,n,footprint)*connected;
    [branch] if (aoFade.w!=2 && continuity>0) {
        float3 wn = normalize(toWorld(n));
        // Radial blend about the stereo midpoint, independent of grid snaps.
        float blend = coarseEye.w>0 ? smoothstep(0.65*coarseScale.y,coarseScale.y,distanceToHead) : 0;
        float geom = 0;
        [branch] if (blend<1 && margin>6.0) {
            float support=tex3Dlod(occupancy,float4(cell*eyeCell.w,0)).r;
            [branch] if (support>0.04)
                geom = volumeAO(cell,wn)*smoothstep(0.04,0.30,support);
            if (coarseEye.w==0) geom *= smoothstep(6.0,18.0,margin);
        }
        [branch] if (blend>0) geom = lerp(geom,coarseAO(world,wn),blend);
        // Reject disconnected depth on either axis without extra Z taps.
        occ = max(occ,geom*continuity);
    }
    float fade = saturate((aoFade.y-distanceToHead)/max(aoFade.y-aoFade.x,1e-5));
    float obscurance = min(0.95,min(0.30,0.65*occ) * aoFade.z);
    float confidence=1.0-smoothstep(0.64,1.0,extent2);
    return float4(1.0 - confidence*fade*obscurance,stored,0,1);
}

float depthTolerance(float z) {
    // At low AO resolutions adjacent samples on a slope can differ more
    // than 0.3% in depth. Bound the acceptance at 0.6% for silhouettes.
    return max(z*worldX.w,0.35);
}

float4 BilateralPS(float2 uv : TEXCOORD0) : COLOR0 {
    float2 center = tex2Dlod(field,float4(uv,0,0)).rg;
    [branch] if (center.y<=0 || center.y>=eyeOffset.w)
        return float4(1,center.y,0,1);
    float2 a=tex2Dlod(field,float4(uv-2*axis.xy,0,0)).rg;
    float2 b=tex2Dlod(field,float4(uv-axis.xy,0,0)).rg;
    float2 c=tex2Dlod(field,float4(uv+axis.xy,0,0)).rg;
    float2 d=tex2Dlod(field,float4(uv+2*axis.xy,0,0)).rg;
    float4 values=float4(a.x,b.x,c.x,d.x);
    // A constant footprint has identical output for any depth weights.
    [branch] if (all(values==center.x)) return float4(center,0,1);
    float4 delta=(float4(a.y,b.y,c.y,d.y)-center.y)/depthTolerance(center.y);
    float4 weights=float4(1,4,4,1)*exp2(-delta*delta);
    float sum=6*center.x+dot(weights,values);
    float total=6+dot(weights,float4(1,1,1,1));
    return float4(sum/total,center.y,0,1);
}

// Shared light-space depth maps. The scene depth only identifies the receiver.
// D3D9 rasterises at integer centres. Convert to texture centres before PCF.
sampler2D sunAtlas : register(s3);
float4 sunFade : register(c25);
float4 sunlight : register(c10); // opacity, reciprocal atlas edge, first resident tile
float4 lightX : register(c11);
float4 lightY : register(c12);
float4 lightZ : register(c13);
float4 lightBias : register(c14);
float4 resident0 : register(c15);
float4 resident1 : register(c16);
float4 resident2 : register(c17);
float4 resident3 : register(c18);

float resident(float2 page) {
    float4 ids=float4(0,1,2,3);
    float4 col=saturate(1-abs(page.x-ids));
    float4 row=saturate(1-abs(page.y-ids));
    return dot(row,float4(dot(col,resident0),dot(col,resident1),
                          dot(col,resident2),dot(col,resident3)));
}

float sunVisibility(float3 world) {
    float4 p=float4(world,1);
    float2 q=float2(dot(p,lightX),-dot(p,lightY))*0.5;
    float receiver=dot(p,lightZ)-lightBias.x;
    float2 page=floor(q)-sunlight.zw;
    [branch] if (resident(page)<0.5 || receiver<=0 || receiver>=1) return 1;
    // D3D9 raster centres lie on integers. WRAP keeps PCF continuous
    // through the modulo seam. Never mix a stale neighbouring page.
    float2 texel=frac(q*0.25)/sunlight.y;
    // Quadratic B-spline PCF, separable weights on nine depth comparisons.
    // Continuous weights across texel boundaries avoid a moving stair step.
    float2 centre=floor(texel+0.5);
    float2 t=texel-centre;
    float3 wx=float3(0.5*(0.5-t.x)*(0.5-t.x),0.75-t.x*t.x,0.5*(0.5+t.x)*(0.5+t.x));
    float3 wy=float3(0.5*(0.5-t.y)*(0.5-t.y),0.75-t.y*t.y,0.5*(0.5+t.y)*(0.5+t.y));
    float edge=0.25/sunlight.y;
    float2 lo=floor(texel/edge)*edge;
    float2 hi=lo+edge-1;
    float2 dir=step(hi,centre)-step(centre,lo);
    float2 lower=centre-1, upper=centre+1;
    [branch] if (any(dir!=0)) {
        float2 valid=float2(resident(page+float2(dir.x,0)),resident(page+float2(0,dir.y)));
        if (resident(page+dir)<0.5) valid=0;
        lower=lerp(max(lower,lo),lower,valid);
        upper=lerp(min(upper,hi),upper,valid);
    }
    float shade=0;
    [unroll] for (int j=0;j<3;++j) {
        [unroll] for (int i=0;i<3;++i) {
            float2 tap=clamp(centre+float2(i-1,j-1),lower,upper);
            float z=tex2Dlod(sunAtlas,float4((tap+0.5)*sunlight.y,0,0)).r;
            shade+=wx[i]*wy[j]*saturate((receiver-z)*lightBias.z);
        }
    }
    return 1-sunlight.x*shade;
}

// Reconstruct at eye resolution, rejecting samples across depth discontinuities.
float4 CompositePS(float2 uv : TEXCOORD0) : COLOR0 {
    float z = depthAt(uv);
    // Coverage bounds include the eye offset and are uniform per eye.
    [branch] if (z <= 0 || z >= sunFade.w) return 1.0;
    float sun = 1;
    [branch] if (z < sunFade.z) {
        float3 world = toWorld(float3(ray.xy+uv*ray.zw,1)*z);
        sun = sunVisibility(world);
    }
    [branch] if (aoFade.z==0 || z>=eyeOffset.w) return float4(sun.xxx,1);
    z = min(z,65000.0);
    float2 pos = uv / pixel.zw - 0.5;
    float2 base = floor(pos);
    float2 f = pos - base;
    float2 tc = (base + 0.5) * pixel.zw;
    float2 a = tex2Dlod(field,float4(tc,0,0)).rg;
    float2 b = tex2Dlod(field,float4(tc + float2(pixel.z,0),0,0)).rg;
    float2 c = tex2Dlod(field,float4(tc + float2(0,pixel.w),0,0)).rg;
    float2 d = tex2Dlod(field,float4(tc + pixel.zw,0,0)).rg;
    float4 values = float4(a.x,b.x,c.x,d.x);
    // Fully lit footprints cannot change the shadow result, even if
    // all four depth weights would be rejected at a silhouette.
    [branch] if (all(values == 1.0)) return float4(sun.xxx,1);
    float4 delta = (float4(a.y,b.y,c.y,d.y)-z) / depthTolerance(z);
    float4 weights = float4(1-f.x,f.x,1-f.x,f.x) * float4(1-f.y,1-f.y,f.y,f.y);
    weights *= exp2(-delta*delta);
    float total = dot(weights,float4(1,1,1,1));
    float sum = dot(values,weights);
    // Let unreliable footprints fade continuously instead of toggling
    // between a full contact and white at a single acceptance threshold.
    float visibility = lerp(1.0,sum/max(total,1e-6),smoothstep(0.0,0.006,total));
    return float4(visibility.xxx*sun,1);
}

// Resolve the scaled world to the game's attachments before native-resolution
// passes. Point sampling preserves depth discontinuities and reversed depth.
void ScaleScenePS(float2 uv : TEXCOORD0, out float4 color : COLOR0, out float depth : DEPTH) {
    depth = tex2Dlod(sceneZ,float4(uv,0,0)).r;
    color = tex2Dlod(field,float4(uv,0,0));
}

// Analytic contact field of a rigid world-space oriented box. The depth
// buffer locates the receiving surface only. No neighbour depth search,
// history, actor dependency or voxel support test for the occluder.
float4 PropAO(float2 uv:TEXCOORD0, float4 centre:TEXCOORD1, float4 ax:TEXCOORD2,
              float4 ay:TEXCOORD3, float4 az:TEXCOORD4) : COLOR0 {
    float3 p=positionAt(uv);
    float3 world=toWorld(p);
    float3 delta=centre.xyz-world;
    float3 local=float3(dot(delta,ax.xyz),dot(delta,ay.xyz),dot(delta,az.xyz));
    float3 extent=float3(ax.w,ay.w,az.w);
    float3 gap=abs(local)-extent;
    float dist=length(max(gap,0));
    // Reject the interior of the shape, including its own visible faces.
    [branch] if (p.z<=0 || dist>=centre.w || max(gap.x,max(gap.y,gap.z))<-.04) return 1;
    float jump;
    float3 dx=tangentAt(uv,p,float2(pixel.x,0),jump);
    float3 dy=tangentAt(uv,p,float2(0,pixel.y),jump);
    float3 n=cross(dx,dy);
    float len2=dot(n,n);
    [branch] if (len2<1e-14) return 1;
    n=toWorld(n*(dot(n,p)>0 ? -1:1)*rsqrt(len2));
    float3 normal=float3(dot(n,ax.xyz),dot(n,ay.xyz),dot(n,az.xyz));
    float height=dot(normal,local);
    float radius=dot(abs(normal),extent);
    float facing=saturate(height/max(.06,radius*.65));
    float fade=saturate((aoFade.y-length(world+eyeOffset.xyz))/max(.001,aoFade.y-aoFade.x));
    float weight=1-smoothstep(0,centre.w,dist);
    float shade=min(.48,aoFade.z*.22)*weight*facing*fade;
    return float4(1-shade,1-shade,1-shade,1);
}
