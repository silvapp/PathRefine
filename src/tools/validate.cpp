#include "core/document.hpp"
#include "io/file.hpp"
#include <QCommandLineParser>
#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QJsonDocument>
#include <QSysInfo>
#include <QTextStream>
#include <limits>

using namespace pathrefine;

namespace {
struct Edge { Point a,b; };

std::vector<Edge> edges(const Toolpath& path) {
    std::vector<Edge> result;
    for (const auto& segment : path.segments) {
        for (std::size_t i=1;i<segment.points.size();++i) { result.push_back({segment.points[i-1].precise(),segment.points[i].precise()}); }
    }
    return result;
}

// An independent exhaustive check at vertices and quarter-edge points. It is
// an audit of the returned polylines, not the filters' continuous certificate.
double sampled_distance(const Toolpath& from,const Toolpath& to) {
    const auto target=edges(to);
    double maximum=0;
    for (const auto& segment : from.segments) {
        for (std::size_t i=1;i<segment.points.size();++i) {
            const auto a=segment.points[i-1].precise(),b=segment.points[i].precise();
            for (int k=0;k<=4;++k) {
                const auto p=a*(1-k*.25)+b*(k*.25);
                double nearest=std::numeric_limits<double>::infinity();
                for (const auto& edge : target) {
                    const auto d=edge.b-edge.a,q=p-edge.a;
                    const double length=d.x*d.x+d.y*d.y+d.z*d.z;
                    const double t=length>0 ? std::clamp((q.x*d.x+q.y*d.y+q.z*d.z)/length,0.,1.) : 0;
                    const auto r=q-d*t;
                    nearest=std::min(nearest,r.x*r.x+r.y*r.y+r.z*r.z);
                }
                maximum=std::max(maximum,nearest);
            }
        }
    }
    return std::sqrt(maximum);
}

void require(bool value,const QString& message) { if (!value) { throw std::runtime_error(message.toStdString()); } }

QJsonObject audit(const Document& original,const std::vector<FilterStage>& stages,const QString& output,const QString& label) {
    Document document=original;
    QElapsedTimer timer; timer.start(); document.filter(stages);
    const double milliseconds=timer.nsecsElapsed()/1e6;
    const auto first_result=document.current;
    document.filter(stages);
    require(document.cached && equal_geometry(document.current,first_result),"Cache changed the result.");
    require(document.current.segments.size()==original.current.segments.size(),"Filtering changed segment boundaries.");
    double allowance=0;
    for (const auto& stage : stages) { if (stage.enabled) { allowance+=stage.path_allowance(); } }
    for (std::size_t i=0;i<document.current.segments.size();++i) {
        const auto& a=original.current.segments[i].points; const auto& b=document.current.segments[i].points;
        require(same_point(a.front().precise(),b.front().precise()) && same_point(a.back().precise(),b.back().precise()),"A segment endpoint moved.");
    }
    const double forward=sampled_distance(original.current,document.current),reverse=sampled_distance(document.current,original.current);
    // Toolpaths are stored in float32; this audit includes that quantization.
    require(std::max(forward,reverse)<=allowance+1e-4,"The sampled distance exceeded the pipeline allowance.");
    document.export_file(output);
    const auto imported=Document::import_file(output);
    require(imported.current.segments.size()==document.current.segments.size(),"Export changed segment boundaries.");
    for (std::size_t i=0;i<document.current.segments.size();++i) {
        const auto& before=document.current.segments[i]; const auto& after=imported.current.segments[i];
        require(before.metadata.feed==after.metadata.feed && before.metadata.spindle==after.metadata.spindle && before.metadata.tool_number==after.metadata.tool_number,"Export changed feed, spindle, or tool metadata.");
        require(points_close(before.points.front().precise(),after.points.front().precise(),.001) && points_close(before.points.back().precise(),after.points.back().precise(),.001),"Export changed an endpoint.");
    }
    require(imported.current.z_safe==document.current.z_safe,"Export changed safe Z.");
    return {{"input",QFileInfo(original.source_filename).fileName()},{"pipeline",label},
        {"source_points",double(flatten_path(original.current).size())},{"output_points",double(flatten_path(document.current).size())},
        {"exported_points",double(flatten_path(imported.current).size())},{"filter_ms",milliseconds},
        {"sampled_source_to_result_mm",forward},{"sampled_result_to_source_mm",reverse},
        {"path_allowance_mm",allowance},{"export",QFileInfo(output).fileName()},{"cache_verified",true},{"metadata_verified",true}};
}
} // namespace

int main(int argc,char* argv[]) {
    QCoreApplication app(argc,argv); app.setApplicationName("pathrefine-validate");
    QCommandLineParser parser; parser.setApplicationDescription("Audit native import, filtering, cache, and export; write JSON and Markdown reports.");
    parser.addHelpOption();
    parser.addOption({"output","Report and exported-program directory.","directory","validation"});
    parser.addPositionalArgument("samples","G-code files to validate.","samples..."); parser.process(app);
    QTextStream output(stdout),errors(stderr);
    try {
        require(!parser.positionalArguments().isEmpty(),"Pass at least one G-code file.");
        QDir directory(parser.value("output")); require(QDir().mkpath(directory.absolutePath()),"Cannot create the report directory.");
        QJsonArray rows;
        for (const auto& sample : parser.positionalArguments()) {
            const auto document=Document::import_file(sample);
            auto noise=make_stage(FilterType::noise_smoothing);
            auto detector=make_stage(FilterType::corner_detection);
            std::vector<std::pair<QString,std::vector<FilterStage>>> pipelines;
            auto analytic=document;
            analytic.filter({detector,noise});
            if (std::any_of(analytic.current.segments.begin(),analytic.current.segments.end(),
                [](const auto& segment) { return !segment.curves.empty(); })) {
                bool blocked=false;
                try { analytic.require_exportable(); } catch (const std::invalid_argument&) { blocked=true; }
                require(blocked,"An unsampled spline was accepted for export.");
            }
            auto adaptive=make_stage(FilterType::adaptive_resampling);
            auto rounding=make_stage(FilterType::corner_rounding);
            pipelines.push_back({"corner_rounding",{rounding}});
            pipelines.push_back({"adaptive",{adaptive}});
            pipelines.push_back({"noise_then_adaptive",{noise,adaptive}});
            pipelines.push_back({"corners_noise_adaptive",{detector,noise,adaptive}});
            for (const auto& pipeline : pipelines) {
                const auto name=QFileInfo(sample).completeBaseName()+"_"+pipeline.first+"."+QFileInfo(sample).suffix();
                rows.append(audit(document,pipeline.second,directory.filePath(name),pipeline.first));
                output<<QFileInfo(sample).fileName()<<": "<<pipeline.first<<" passed\n"; output.flush();
            }
        }
        const QJsonObject report{{"platform",QSysInfo::prettyProductName()},{"architecture",QSysInfo::currentCpuArchitecture()},
            {"qt",qVersion()},{"coordinate_storage","float32; float64 within and between filtering stages"},
            {"distance_audit","Distances are sampled in both directions at vertices and quarter-edge points."},
            {"results",rows}};
        write_file_atomically(directory.filePath("report.json"),QJsonDocument(report).toJson(QJsonDocument::Indented));
        QString markdown="# Native PathRefine validation\n\nPlatform: "+QSysInfo::prettyProductName()+"; Qt "+qVersion()+".\n\n";
        markdown+="Every case passed import, filtering, exact endpoint retention, cache reuse, export, and metadata checks. Distances are sampled in both directions at vertices and quarter-edge points.\n\n";
        markdown+="| Input | Pipeline | Points in → out | Filter (ms) | Max sampled distance (mm) |\n|---|---|---:|---:|---:|\n";
        for (const auto& value : rows) {
            const auto row=value.toObject();
            markdown+=QString("| %1 | %2 | %3 → %4 | %5 | %6 |\n").arg(row["input"].toString(),row["pipeline"].toString())
                .arg(row["source_points"].toInt()).arg(row["output_points"].toInt()).arg(row["filter_ms"].toDouble(),0,'f',2)
                .arg(std::max(row["sampled_source_to_result_mm"].toDouble(),row["sampled_result_to_source_mm"].toDouble()),0,'f',6);
        }
        write_file_atomically(directory.filePath("report.md"),markdown.toUtf8());
        output<<"Reports: "<<directory.absolutePath()<<"\n";
        return 0;
    } catch (const std::exception& error) { errors<<error.what()<<"\n"; return 1; }
}
