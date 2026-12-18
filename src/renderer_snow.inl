    struct SnowField {
        static constexpr int edge=384;
        static constexpr int blockSize=12;
        static constexpr int blocks=edge/blockSize;
        static constexpr double cell=.042;
        Vec center{};
        std::array<Vec,3> axes{};
        std::array<int,2> origin{};
        std::array<bool,blocks*blocks> occupied{};
        std::vector<float> height;
        std::array<std::array<double,4>,edge> bankX{},bankY{};
        std::optional<std::array<int,2>> bankOrigin;
        Vec minimum{},maximum{};
        int tick{-1};
        bool active{};

        Vec toField(Vec position) const {
            const Vec offset=position-center;
            return {dot(offset,axes[0])/cell-origin[0]-.5,
                    dot(offset,axes[1])/cell-origin[1]-.5,
                    dot(offset,axes[2])};
        }

        void prepareBankNoise() {
            if (bankOrigin==origin) return;
            bankOrigin=origin;
            constexpr Vec fineWave{1.31,-1.16,.49}, coarseWave{.23,.75,.29};
            const double finePhase=dot(center,fineWave)/cell, coarsePhase=dot(center,coarseWave)/cell;
            const double fineX=dot(axes[0],fineWave), fineY=dot(axes[1],fineWave);
            const double coarseX=dot(axes[0],coarseWave), coarseY=dot(axes[1],coarseWave);
            for (int i=0;i<edge;++i) {
                const double x=origin[0]+i+.5,y=origin[1]+i+.5;
                const double a=coarsePhase+x*coarseX,b=finePhase+x*fineX,c=y*coarseY,d=y*fineY;
                bankX[i]={std::sin(a),std::cos(a),std::sin(b),std::cos(b)};
                bankY[i]={std::sin(c),std::cos(c),std::sin(d),std::cos(d)};
            }
        }

        bool update(const SnowTracks& tracks,Vec focus,double time) {
            // The field covers the current view; stamps keep their planet-space
            // positions when the camera follows a different Invoker or teleports.
            const Vec radial=unit(focus);
            const Vec reference=radial*planetRadius;
            const bool newCenter=length(center-reference)>512;
            if (newCenter) {
                center=reference;
                axes=frameAt(radial);
                bankOrigin.reset();
            }
            const Vec offset=focus-center;
            const std::array nextOrigin{
                blockSize*int(std::floor(dot(offset,axes[0])/(cell*blockSize)))-edge/2,
                blockSize*int(std::floor(dot(offset,axes[1])/(cell*blockSize)))-edge/2};
            const int nextTick=int(time*15);
            // Rate-limit rebuilding the replacement terrain while actors move.
            if (!newCenter && nextOrigin==origin && nextTick==tick) return false;
            origin=nextOrigin;
            tick=nextTick;
            active=false;
            minimum={edge,edge,1e20};
            maximum={0,0,-1e20};
            for (const auto& stamp:tracks.stamps()) {
                const Vec delta=stamp.position-focus;
                if (dot(delta,delta)>20*20) continue;
                const Vec p=toField(stamp.position);
                const double radius=(stamp.swept ? 1.96 : 1.72)*std::max(stamp.halfWidth,stamp.halfLength)/cell;
                const int x0=std::max(1,int(std::floor(p.x-radius)));
                const int y0=std::max(1,int(std::floor(p.y-radius)));
                const int x1=std::min(edge-2,int(std::ceil(p.x+radius)));
                const int y1=std::min(edge-2,int(std::ceil(p.y+radius)));
                if (x0>x1 || y0>y1) continue;
                const double age=std::max(0.0,time-stamp.loadedUntil)/SnowTracks::recoverySeconds;
                if (age>=1) continue;
                const double remaining=(1-std::clamp((age-.12)/.88,0.0,1.0))*
                                       SnowTracks::loadedFraction(time-stamp.time,stamp.depth);
                const Vec forward=unit(stamp.forward-axes[2]*dot(stamp.forward,axes[2]),axes[1]);
                const double fx=dot(forward,axes[0]), fy=dot(forward,axes[1]);
                minimum=min(minimum,{double(x0-1),double(y0-1),p.z-.7});
                maximum=max(maximum,{double(x1+1),double(y1+1),p.z+.7});
                if (!active) {
                    height.assign(edge*edge,0);
                    occupied.fill(false);
                    active=true;
                }
                for (int by=(y0-1)/blockSize; by<=(y1+1)/blockSize; ++by)
                    for (int bx=(x0-1)/blockSize; bx<=(x1+1)/blockSize; ++bx) occupied[by*blocks+bx]=true;
                if (stamp.swept) prepareBankNoise();
                for (int y=y0; y<=y1; ++y) for (int x=x0; x<=x1; ++x) {
                    const double dx=(x-p.x)*cell, dy=(y-p.y)*cell;
                    const double lateral=(dx*fy-dy*fx)/stamp.halfWidth;
                    const double along=(dx*fx+dy*fy)/stamp.halfLength;
                    const auto smooth=[](double t) { t=std::clamp(t,0.0,1.0); return t*t*(3-2*t); };
                    double profile=0;
                    if (stamp.swept) {
                        // Form a broad slot with a continuous floor. World-fixed
                        // variation in each bank avoids a repeat at stamp spacing.
                        // Reuse the two world-space sine sums across overlapping stamps.
                        const auto& a=bankX[x];
                        const auto& b=bankY[y];
                        const double variation=.63*(a[0]*b[1]+a[1]*b[0])+.37*(a[2]*b[3]+a[3]*b[2]);
                        const double across=std::abs(lateral);
                        const double run=smooth((1.31-std::abs(along))/.63);
                        const double base=smooth((.97-across)/.70);
                        const double shoulder=smooth(1-std::abs(across-(1.11+.083*variation))/.54);
                        const double outside=std::clamp(lateral*stamp.bank,-1.0,1.0);
                        const double nose=smooth(1-std::abs(along-1.10)/.59)*smooth((1.12-across)/.55);
                        const double berm=.24+.14*stamp.powder+(.064+.044*stamp.powder)*variation+.13*outside;
                        profile=run*(shoulder*berm-base)+(.17+.12*stamp.powder)*nose;
                    } else {
                        const double r=std::hypot(lateral,along);
                        const double nx=lateral/std::max(r,.01), ny=along/std::max(r,.01);
                        const double lobes=nx*(4*nx*nx-3);
                        const double crest=1.17+.09*lobes+.055*ny;
                        const double piled=(.33+.06*lobes-.075*ny)*smooth(1-std::abs(r-crest)/.46);
                        profile=piled-smooth((1-r)/.58);
                    }
                    const float displacement=float(profile*stamp.depth*remaining);
                    auto& sample=height[std::size_t(y)*edge+x];
                    if (displacement<0) sample=std::min(sample,displacement);
                    else if (sample>=0) sample=std::max(sample,displacement);
                }
            }
            return true;
        }

        bool overlaps(Vec lo,Vec hi) const {
            if (hi.x<minimum.x || hi.y<minimum.y || hi.z<minimum.z ||
                lo.x>maximum.x || lo.y>maximum.y || lo.z>maximum.z) return false;
            const int x0=int(std::max(lo.x,0.0))/blockSize, y0=int(std::max(lo.y,0.0))/blockSize;
            const int x1=int(std::min(hi.x,double(edge-1)))/blockSize;
            const int y1=int(std::min(hi.y,double(edge-1)))/blockSize;
            for (int y=y0; y<=y1; ++y)
                for (int x=x0; x<=x1; ++x) if (occupied[y*blocks+x]) return true;
            return false;
        }

        Vertex deform(Vertex vertex) const {
            const Vec p=toField(vertex.position);
            if (p.x<minimum.x || p.y<minimum.y || p.z<minimum.z ||
                p.x>=maximum.x || p.y>=maximum.y || p.z>=maximum.z) return vertex;
            const int x=int(p.x), y=int(p.y);
            const double fx=p.x-x, fy=p.y-y;
            const auto at=[&](int ix,int iy) { return double(height[std::size_t(iy)*edge+ix]); };
            const auto blend=[](double a,double b,double t) { return a+(b-a)*t; };
            const double a=at(x,y),b=at(x+1,y),c=at(x,y+1),d=at(x+1,y+1);
            const Vec up=unit(vertex.position);
            const double altitudeFade=std::clamp(std::min(p.z-minimum.z,maximum.z-p.z)/.24,0.0,1.0);
            const double edgeDistance=cell*std::min({p.x,p.y,edge-1-p.x,edge-1-p.y});
            const double edgeFade=std::clamp(edgeDistance/.70,0.0,1.0);
            const double support=SnowTracks::slopeSupport(dot(vertex.normal,up))*altitudeFade*edgeFade*edgeFade*(3-2*edgeFade);
            const double displacement=blend(blend(a,b,fx),blend(c,d,fx),fy)*support;
            vertex.position=vertex.position+up*displacement;
            const Vec gradient=(axes[0]*blend(b-a,d-c,fy)+axes[1]*blend(c-a,d-b,fx))*(support/cell);
            vertex.normal=unit(vertex.normal-gradient,up);
            // The terrain material reads separate amounts for loose berms and
            // pressure-polished snow. Codes up to 32 remain available for LOD.
            const double disturbance=std::abs(displacement)+length(gradient)*.035;
            const double cover=104*std::clamp(disturbance/.041,0.0,1.0);
            const double compression=112*std::clamp((-displacement-.012)/.14,0.0,1.0);
            const auto coverage=std::uint32_t(std::lround(cover+compression));
            vertex.color=(vertex.color&0x00ffffffu)|(std::max(vertex.color>>24,coverage)<<24);
            return vertex;
        }
    };

    bool prepareSnowField(const Camera& camera) {
        const auto* tracks=camera.snowTracks;
        const Vec eye=camera.eye-camera.planetCenter;
        if (!tracks || tracks->stamps().empty()) {
            snowField.tick=-1;
            return false;
        }
        Vec focus=eye;
        if (camera.snowFocus) {
            const Vec up=unit(*camera.snowFocus);
            const Vec offset=eye-*camera.snowFocus;
            const Vec tangent=offset-up*dot(offset,up);
            focus=*camera.snowFocus+tangent*std::min(1.0,2.5/std::max(length(tangent),.01));
        }
        if (snowField.update(*tracks,focus,tracks->time())) ++snowFieldGeneration;
        return snowField.active;
    }

    void uploadSnowPowder(const Camera& camera) {
        snowPowderMesh.count=0;
        const auto* snow=camera.snowTracks;
        if (!snow || snow->lifts().empty()) return;
        const Vec eye=camera.eye-camera.planetCenter;
        struct Puff {
            Vec position;
            double depth, width, height, angle, shape;
            std::uint32_t tint;
        };
        constexpr std::size_t maxPuffs=256;
        std::vector<Puff> puffs;
        puffs.reserve(maxPuffs);
        for (auto lift=snow->lifts().rbegin(); lift!=snow->lifts().rend() && puffs.size()<maxPuffs; ++lift) {
            if (length(lift->position-eye)>27) continue;
            const double age=snow->time()-lift->time;
            if (age<=0) continue;
            const Vec forward=unit(lift->forward-lift->up*dot(lift->forward,lift->up));
            const Vec side=unit(cross(forward,lift->up));
            const double day=.49+.42*std::max(0.0,dot(unit(camera.sunDirection),lift->up));
            std::uint32_t random=lift->seed*747796405u+2891336453u;
            const auto vary=[&]() {
                random^=random<<13;
                random^=random>>17;
                random^=random<<5;
                return double(random&65535u)/65535;
            };
            const bool thrown=lift->side!=0;
            const int dustCount=int((thrown ? 11 : 7)*lift->powder)+2;
            const int clods=thrown ? 13 : 7;
            for (int i=0; i<dustCount+clods && puffs.size()<maxPuffs; ++i) {
                const bool dust=i<dustCount;
                const double delay=(dust?.046:.024)*vary();
                const double flight=age-delay;
                const double lifetime=dust ? .38+.25*vary() : .19+.28*vary();
                const double progress=flight/lifetime;
                const double lateral=vary()*2-1;
                const double speed=.18+.59*vary();
                const double phase=vary();
                if (progress<=0 || progress>=1) continue;
                const double scale=lift->scale;
                const double rise=dust ? (.26+.40*phase)*flight-.44*flight*flight :
                                         (.86+.70*phase)*flight-3.85*flight*flight;
                const double plumeHeight=rise*(thrown ? 1.40 : 1.0);
                if (plumeHeight<-.016) continue;
                const double spread=(.07+flight*speed)*lateral+
                                    (thrown ? lift->side*(.025+flight*(.50+.82*phase+.064*lift->momentum)) : 0);
                const Vec pos=lift->position+side*(spread*scale)-
                              forward*((.012+flight*(.14+.43*phase+.045*lift->momentum))*scale)+lift->up*(plumeHeight*scale);
                const double viewDepth=dot(pos-eye,camera.forward);
                if (viewDepth<=camera.nearPlane+.03) continue;
                const double halfWidth=(dust ? .064+(.19+.13*phase)*progress : .009+.025*phase)*scale;
                const double halfHeight=halfWidth*(dust ? .78+.3*phase : .48+.34*phase);
                const double onset=std::min(1.0,flight/(dust ? .063 : .013));
                const double fade=1-progress;
                const double opacity=onset*fade*fade*lift->strength*(dust ? .25+.29*lift->powder : .96);
                const auto channel=[](double value) { return std::uint32_t(std::lround(255*std::clamp(value,0.0,1.0))); };
                const std::uint32_t tint=channel(day*.91) | (channel(day*.96)<<8) |
                                         (channel(day)<<16) | (channel(opacity)<<24);
                puffs.push_back({pos+camera.planetCenter,viewDepth,halfWidth,halfHeight,(phase-.5)*1.5+age*lateral,dust ? .5+phase : -phase-.01,tint});
            }
        }
        if (puffs.empty()) return;
        std::sort(puffs.begin(),puffs.end(),[](const Puff& a,const Puff& b) { return a.depth>b.depth; });
        std::vector<GpuVertex> vertices;
        vertices.reserve(6*puffs.size());
        constexpr int indices[]{0,1,2,2,1,3};
        for (const auto& puff:puffs) {
            const double c=std::cos(puff.angle), s=std::sin(puff.angle);
            const Vec right=(camera.right*c+camera.up*s)*puff.width;
            const Vec up=(camera.up*c-camera.right*s)*puff.height;
            for (const int corner:indices) {
                const double x=(corner&1) ? 1 : -1, y=(corner&2) ? 1 : -1;
                vertices.push_back(packVertex({puff.position+right*x+up*y,{x,y,puff.shape},puff.tint}));
            }
        }
        upload(snowPowderMesh,vertices);
    }

    static Vertex unpackSnowVertex(const GpuVertex& v) {
        return {{double(v.hi[0])+v.lo[0],double(v.hi[1])+v.lo[1],double(v.hi[2])+v.lo[2]},
                {v.normal[0],v.normal[1],v.normal[2]},v.color};
    }

    bool selectSnowPage(TerrainPage& page) {
        page.snowDraw=false;
        if (page.snowSelectionRevision==snowFieldGeneration) return !page.snowAffected.empty();
        page.snowSelectionRevision=snowFieldGeneration;
        page.snowAffected.clear();
        const Vec center=snowField.toField(page.bounds.center());
        const Vec half=(page.bounds.hi-page.bounds.lo)*.5;
        const Vec reach{dot(half,abs(snowField.axes[0]))/SnowField::cell,
                        dot(half,abs(snowField.axes[1]))/SnowField::cell,
                        dot(half,abs(snowField.axes[2]))};
        if (!snowField.overlaps(center-reach,center+reach)) return false;
        const auto& base=page.snowSource;
        for (std::size_t i=0;i<base.size();i+=3) {
            const Vec a=snowField.toField(unpackSnowVertex(base[i]).position);
            const Vec b=snowField.toField(unpackSnowVertex(base[i+1]).position);
            const Vec c=snowField.toField(unpackSnowVertex(base[i+2]).position);
            if (snowField.overlaps(min(a,min(b,c)),max(a,max(b,c)))) page.snowAffected.push_back(std::uint32_t(i));
        }
        return !page.snowAffected.empty();
    }

    void prepareSnowPage(TerrainPage& page,unsigned n) {
        if (page.snowMeshRevision!=snowFieldGeneration || page.snowMeshDivisions!=n) {
            constexpr unsigned maxDivisions=16;
            const auto& base=page.snowSource;
            std::vector<GpuVertex> result;
            result.reserve(base.size()+3*(n*n-1)*page.snowAffected.size());
            std::size_t passed=0;
            for (const auto i:page.snowAffected) {
                result.insert(result.end(),base.begin()+passed,base.begin()+i);
                passed=i+3;
                const Vertex a=unpackSnowVertex(base[i]), b=unpackSnowVertex(base[i+1]), c=unpackSnowVertex(base[i+2]);
                std::array<GpuVertex,(maxDivisions+1)*(maxDivisions+1)> grid;
                const auto index=[=](unsigned u,unsigned v) { return v*(maxDivisions+1)+u; };
                for (unsigned v=0;v<=n;++v) for (unsigned u=0;u+v<=n;++u) {
                    const double fb=double(u)/n,fc=double(v)/n,fa=1-fb-fc;
                    Vertex p{a.position+(b.position-a.position)*fb+(c.position-a.position)*fc,
                             unit(a.normal*fa+b.normal*fb+c.normal*fc,a.normal),a.color&0xff000000u};
                    for (unsigned shift=0;shift<24;shift+=8) {
                        const auto channel=[&](const Vertex& vertex) { return (vertex.color>>shift)&255u; };
                        p.color|=std::uint32_t(std::lround(channel(a)*fa+channel(b)*fb+channel(c)*fc))<<shift;
                    }
                    grid[index(u,v)]=packVertex(snowField.deform(p));
                }
                for (unsigned v=0;v<n;++v) for (unsigned u=0;u+v<n;++u) {
                    result.push_back(grid[index(u,v)]);
                    result.push_back(grid[index(u+1,v)]);
                    result.push_back(grid[index(u,v+1)]);
                    if (u+v+1<n) {
                        result.push_back(grid[index(u+1,v)]);
                        result.push_back(grid[index(u+1,v+1)]);
                        result.push_back(grid[index(u,v+1)]);
                    }
                }
            }
            result.insert(result.end(),base.begin()+passed,base.end());
            upload(page.snowMesh,result);
            page.snowMeshRevision=snowFieldGeneration;
            page.snowMeshDivisions=n;
        }
        snowFrameVertices+=page.snowMesh.count;
        page.snowDraw=true;
    }

    void prepareSnowPages(const std::vector<TerrainPage*>& pages) {
        if (pages.empty()) return;
        // Pick one subdivision level before replacing any draw stream. Page
        // order must never leave one side of a crossing flat and the other carved.
        constexpr std::size_t maximumFrameVertices=192000;
        std::size_t base=0,affected=0;
        unsigned nominal=16;
        for (const auto* page:pages) {
            base+=page->snowSource.size();
            affected+=page->snowAffected.size();
            nominal=std::min(nominal,page->snowDivisions);
        }
        if (base>maximumFrameVertices) return;
        const auto fit=unsigned(std::sqrt(1.0+double(maximumFrameVertices-base)/(3*affected)));
        const auto divisions=std::min(nominal,fit);
        for (auto* page:pages) prepareSnowPage(*page,divisions);
    }
