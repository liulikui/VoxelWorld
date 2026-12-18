void appendSnowBeacon(std::vector<Vertex>& batch, const SnowTracks::Invoker& contact, bool selected) {
    const Vec radial=unit(contact.ground);
    const Vec forward=unit(contact.direction-radial*dot(contact.direction,radial),frameAt(radial)[0]);
    const Vec across=cross(forward,radial);
    const Vec axis=unit(radial+forward*(.12*contact.pitch)+across*(.12*contact.turn));
    const Vec origin=contact.ground-radial*contact.sink;
    const Vec right=unit(cross(forward,axis),across), along=cross(axis,right);
    const Vec shell=selected ? Vec{.13,.49,.54} : Vec{.62,.32,.14};
    const Vec trim=selected ? Vec{.62,.97,.96} : Vec{1,.75,.33};
    constexpr int sides=8;
    struct Ring { double height,radius; };
    constexpr Ring rings[]{{.016,.035},{.80,.425},{.89,.508},{.94,.518},{.98,.489},
                           {1.02,.489},{1.06,.518},{1.12,.508},{1.22,.425},{1.97,.028}};
    std::array<Vec,sides> facet;
    for (int i=0;i<sides;++i) {
        const double angle=(i+.5)*(2*pi/sides);
        facet[i]=right*std::cos(angle)+along*std::sin(angle);
    }
    for (int i=0;i<sides;++i) {
        const Vec a=facet[i], b=facet[(i+1)%sides], outward=unit(a+b);
        for (std::size_t row=0;row+1<std::size(rings);++row) {
            const auto low=rings[row], high=rings[row+1];
            const Vec p=origin+axis*low.height, q=origin+axis*high.height;
            const double tint=(i%3==1?.80:1.0)*(row==0?.65:1);
            const auto material=row==4 ? color(trim*.105,255) :
                row>=2 && row<=6 ? color(shell*.71+Vec{.10,.116,.119},254) : color(shell*tint,254);
            flatTriangle(batch,p+a*low.radius,p+b*low.radius,q+b*high.radius,outward,material);
            flatTriangle(batch,p+a*low.radius,q+b*high.radius,q+a*high.radius,outward,material);
        }
        flatTriangle(batch,origin+axis*2,origin+axis*1.97+a*.028,origin+axis*1.97+b*.028,axis,color(trim,254));
    }
}

struct SnowTrail {
    Vec origin, up, right, forward;

    explicit SnowTrail(const Planet& planet) {
        up=planet.ecologySite(Biome::Snow);
        origin=planet.surface(up);
        const auto axes=frameAt(up);
        double best=-std::numeric_limits<double>::infinity();
        for (int i=0;i<24;++i) {
            const double angle=i*(2*pi/24);
            const Vec heading=axes[0]*std::cos(angle)+axes[1]*std::sin(angle);
            double skyline=0;
            for (const double distance : {1400.,3200.,6500.,9300.}) {
                const auto point=planet.surface(unit(origin+heading*distance));
                skyline=std::max(skyline,dot(point-origin,up)/distance);
            }
            const auto entry=planet.surface(unit(origin+heading*18));
            const double score=-std::abs(skyline-.22)-.45*std::abs(dot(entry-origin,up)/18);
            if (score>best) { best=score; forward=heading; }
        }
        right=cross(forward,up);
    }

    Vec position(const Planet& planet,double x,double y) const {
        return planet.surface(unit(origin+right*x+forward*y));
    }

    Vec sun() const { return unit(up*.73-right*.62-forward*.43); }
};

struct SnowTrailScenery {
    static constexpr auto id=std::numeric_limits<std::uint64_t>::max()-9;
    struct RockRange { Box bounds; std::size_t first,count; };
    Box bounds{};
    std::vector<GpuVertex> vertices;
    std::vector<Triangle> rockTriangles;
    std::vector<RockRange> rocks;

    double hitFraction(Vec from,Vec to) const {
        double fraction=1;
        const Vec delta=to-from;
        for (const auto& rock:rocks) {
            double entry=0,exit=fraction;
            if (!clip(rock.bounds,from,delta,entry,exit)) continue;
            for (std::size_t i=rock.first;i<rock.first+rock.count;++i) {
                const auto hit=triangleRay(rockTriangles[i],from,to);
                if (hit.state==Hit::State::Contact) fraction=std::min(fraction,hit.fraction);
            }
        }
        return fraction;
    }
};

SnowTrailScenery snowTrailScenery(const Planet& planet,const SnowTrail& trail) {
    std::vector<Vertex> mesh;
    SnowTrailScenery result;
    struct Rock { double x,y,width,length,height,phase; };
    constexpr Rock rocks[]{
        {-3.7,2.7,1.29,1.46,1.09,.6}, {-5.1,5.1,2.58,2.35,2.42,2.5},
        {4.55,6.7,1.74,2.02,1.21,4.1}, {7.6,8.4,2.34,2.59,2.18,3.9},
        {-4.5,11.8,1.30,1.01,.85,3.1}, {-8.8,15.4,3.85,3.53,4.91,.8},
        {4.26,14.4,1.43,1.51,1.05,.7}, {8.3,16.6,2.98,2.39,3.10,3.5},
        {-4.75,20.2,1.56,2.15,1.98,5.1}, {4.32,21.5,1.45,2.29,1.72,3.9},
        {-10.0,26,5.09,4.24,5.75,2.2}, {10.8,29.4,5.04,5.80,4.82,3.4},
        {-5.8,36.0,3.24,4.87,3.12,2.9}, {6.2,41.5,3.10,3.46,2.76,3.1},
        {-10.2,47.5,5.52,5.81,6.85,.7}, {14.4,54,6.27,8.41,8.02,2.5},
        {-23,62,10.4,15.5,16.0,1.9}, {19,72,9,11,12.7,4.7},
        {-28,91,15.0,10.0,19.6,2.4}, {24,101,12.0,14.5,16.8,.5}
    };
    constexpr int sides=28;
    const auto rockAt=[&](const Rock& rock) {
        const auto first=mesh.size();
        const Vec center=trail.position(planet,rock.x,rock.y);
        const auto ringPoint=[&](int i,double h,double radius) {
            const double theta=i*(2*pi/sides)+rock.phase;
            const double jagged=1+.17*std::cos(theta*3+rock.phase)+.09*std::sin(theta*5-2*h)
                                 +.042*std::cos(theta*11+2*h);
            const double tilt=(.085*std::cos(theta-1.1)+.035*std::sin(theta*4))*radius;
            return center+trail.right*(rock.width*(radius*jagged*std::cos(theta)+.17*h))
                +trail.forward*(rock.length*radius*jagged*std::sin(theta))
                +trail.up*(rock.height*(h+tilt));
        };
        const auto edge=[&](int i) {
            const double theta=i*(2*pi/sides)+rock.phase;
            return .65+.09*std::sin(theta*2+rock.phase)+.047*std::cos(theta*5+rock.phase);
        };
        const auto side=[&](int i,int row) {
            switch (row) {
            case 0: return ringPoint(i,-.45,.81);
            case 1: return ringPoint(i,.13,.97);
            case 2: return ringPoint(i,.33,1);
            case 3: return ringPoint(i,.47+.05*std::cos(i*(6*pi/sides)),.90);
            default: return ringPoint(i,edge(i),.775);
            }
        };
        const auto pack=planet.snowpack(unit(center),length(center)-planetRadius);
        const auto climate=planet.climate(unit(center),length(center)-planetRadius);
        const double thickness=std::clamp(.05+rock.height*.061+pack.thickness*.33,.16,.78);
        const auto cap=[&](int i,int row) {
            const double angle=i*(2*pi/sides);
            const double overhang=.79+.085*std::sin(3*angle+rock.phase)+.06*std::cos(7*angle-rock.phase);
            const double lee=thickness*(.86+.20*std::sin(angle+rock.phase));
            switch (row) {
            case 0: return side(i,4);
            case 1: return ringPoint(i,edge(i)+.035,overhang)+trail.up*(lee*.42);
            case 2: return ringPoint(i,.83+.32*(edge(i)-.65),.61+.11*overhang)+trail.up*lee;
            case 3: return ringPoint(i,.96,.43)+trail.up*(.63*thickness+.37*lee);
            case 4: return ringPoint(i,1.016,.21)+trail.up*(.85*thickness+.15*lee);
            default: return ringPoint(0,1.042,0)+trail.up*thickness;
            }
        };
        const auto snow=color({.27,.73,.38},224);
        const auto emitRing=[&](const auto& point,int row,int last,int i,std::uint32_t tint,bool powdered) {
            const auto sampled=[&](int slice,int ring) {
                const Vec p=point(slice,ring);
                if (powdered && ring==last) return vertex(p,trail.up,tint);
                const Vec across=point(slice+1,ring)-point(slice-1,ring);
                const Vec up=point(slice,std::min(last,ring+1))-point(slice,std::max(0,ring-1));
                const Vec normal=unit(cross(across,up),trail.up);
                return vertex(p,normal,tint);
            };
            const auto a=sampled(i,row),b=sampled(i+1,row),c=sampled(i+1,row+1),d=sampled(i,row+1);
            mesh.insert(mesh.end(),{a,b,c});
            if (!powdered || row+1!=last) mesh.insert(mesh.end(),{a,c,d});
        };
        for (int i=0;i<sides;++i) {
            for (int row=0;row<4;++row) {
                const double mineral=.83+.12*std::cos(i*(10*pi/sides)+rock.phase)+.12*std::sin(2.18*row+i*.51);
                const Vec stone{(climate.temperature+25)/55,climate.moisture,.54+.31*mineral};
                emitRing(side,row,4,i,color(stone,0),false);
            }
            for (int row=0;row<5;++row) emitRing(cap,row,5,i,snow,true);
        }
        Box bounds{center,center};
        const auto start=result.rockTriangles.size();
        for (std::size_t i=first;i<mesh.size();i+=3) {
            const Triangle triangle{{mesh[i].position,mesh[i+1].position,mesh[i+2].position}};
            for (const auto p:triangle.vertices) { bounds.lo=min(bounds.lo,p); bounds.hi=max(bounds.hi,p); }
            result.rockTriangles.push_back(triangle);
        }
        result.rocks.push_back({bounds,start,result.rockTriangles.size()-start});
    };
    for (const auto& rock:rocks) rockAt(rock);

    const auto branch=[&](Vec base,Vec tip,double start,double end,std::uint32_t material) {
        const auto axes=frameAt(unit(tip-base));
        for (int side=0;side<6;++side) {
            const double angle=side*pi/3, next=(side+1)*pi/3;
            const Vec a=axes[0]*std::cos(angle)+axes[1]*std::sin(angle);
            const Vec b=axes[0]*std::cos(next)+axes[1]*std::sin(next);
            flatTriangle(mesh,base+a*start,base+b*start,tip+b*end,a+b,material);
            flatTriangle(mesh,base+a*start,tip+b*end,tip+a*end,a+b,material);
        }
    };
    constexpr std::array snags{Vec{-6.2,9.4,2.9},Vec{6.0,12.9,2.0},Vec{-8.2,21.4,4.4},
                               Vec{7.0,24.8,3.2},Vec{-7.9,39.4,5.4},Vec{10.7,44.5,3.8}};
    const auto wood=color({.20,.16,.12},254);
    const auto between=[](Vec a,Vec b,double t) { return a+(b-a)*t; };
    for (const Vec snag:snags) {
        const auto base=trail.position(planet,snag.x,snag.y)-trail.up*.22;
        const auto bend=base+trail.up*(snag.z*.54)+trail.right*(snag.x*.044);
        const auto tip=bend+trail.up*(snag.z*.46)-trail.right*(snag.x*.087);
        branch(base,bend,snag.z*.058,snag.z*.043,wood);
        branch(bend,tip,snag.z*.044,snag.z*.005,wood);
        for (int i=0;i<6;++i) {
            const double yaw=snag.x+i*2.39996;
            const Vec out=trail.right*std::cos(yaw)+trail.forward*std::sin(yaw);
            const double level=.39+.074*i;
            const auto join=level<.54 ? between(base,bend,level/.54) : between(bend,tip,(level-.54)/.46);
            const auto elbow=join+out*(snag.z*(.18-.012*i))+trail.up*(snag.z*.10);
            const auto end=elbow+out*(snag.z*.13)+trail.up*(snag.z*(.10+.019*i));
            branch(join,elbow,snag.z*.021,snag.z*.013,wood);
            branch(elbow,end,snag.z*.013,.006,wood);
            branch(between(elbow,end,.38),elbow+trail.up*(snag.z*.22)-out*(snag.z*.02),snag.z*.008,.004,wood);
        }
    }
    for (int i=0;i<46;++i) {
        const double y=-1+i*.82, s=i%2==0 ? -1.0 : 1.0;
        const double x=s*(2.2+.65*std::sin(i*1.9)+.043*i);
        for (int j=0;j<7;++j) {
            const double angle=i*2.4+j*.8976;
            const Vec direction=trail.right*std::cos(angle)+trail.forward*std::sin(angle);
            const auto base=trail.position(planet,x+.12*std::cos(angle),y+.12*std::sin(angle))-trail.up*.045;
            branch(base,base+trail.up*(.13+.15*(.5+.5*std::cos(i+j*1.4)))+direction*.14,.009,.002,wood);
        }
    }
    result.bounds={trail.origin,trail.origin};
    result.vertices.reserve(mesh.size());
    for (const auto& v:mesh) {
        result.bounds.lo=min(result.bounds.lo,v.position);
        result.bounds.hi=max(result.bounds.hi,v.position);
        result.vertices.push_back(packVertex(v));
    }
    return result;
}
