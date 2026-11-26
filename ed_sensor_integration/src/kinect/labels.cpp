#include "ed/kinect/labels.h"

#include <tue/config/reader_writer.h>

#include <cctype>

// ----------------------------------------------------------------------------------------------------

std::string normalizeLabel(const std::string& label)
{
    std::string result;
    bool separator = false;
    for (unsigned char c : label)
    {
        if (std::isspace(c) || c == '-' || c == '_')
        {
            separator = !result.empty();
            continue;
        }
        if (separator)
            result += '_';
        separator = false;
        result += static_cast<char>(std::tolower(c));
    }
    return result;
}

// ----------------------------------------------------------------------------------------------------

bool LabelMap::load(const std::string& filename, std::string& error)
{
    targets_.clear();

    tue::config::ReaderWriter config;
    if (!config.loadFromYAMLFile(filename))
    {
        error = "cannot read '" + filename + "': " + config.error();
        return false;
    }

    std::unordered_map<std::string, LabelTarget> targets;
    if (config.readArray("labels", tue::config::REQUIRED))
    {
        while (config.nextArrayItem())
        {
            std::string label, kind;
            LabelTarget target;
            config.value("label", label);
            config.value("kind", kind);
            config.value("name", target.name, tue::config::OPTIONAL);

            if (kind == "object")
                target.kind = LabelTarget::OBJECT;
            else if (kind == "category")
                target.kind = LabelTarget::CATEGORY;
            else if (kind == "drop")
                target.kind = LabelTarget::DROP;
            else
            {
                error = "'" + filename + "': label '" + label + "' has unknown kind '" + kind + "'";
                return false;
            }
            targets[normalizeLabel(label)] = target;
        }
        config.endArray();
    }

    if (config.hasError())
    {
        error = "'" + filename + "': " + config.error();
        return false;
    }

    targets_ = std::move(targets);
    return true;
}

// ----------------------------------------------------------------------------------------------------

LabelTarget LabelMap::lookup(const std::string& label) const
{
    const auto it = targets_.find(normalizeLabel(label));
    return it != targets_.end() ? it->second : LabelTarget();
}

// ----------------------------------------------------------------------------------------------------

LabelVotes::Result LabelVotes::vote(const std::string& entity_id, const std::string& type, double confidence)
{
    EntityVotes& votes = votes_per_entity_[entity_id];
    for (auto& total : votes.total_per_type)
        total.second *= decay_;
    votes.total_per_type[type] += confidence;

    // Start with the latest detection, so that it wins a tie
    Result result;
    result.type = type;
    double best = votes.total_per_type[type];
    double sum = 0.0;
    for (const auto& total : votes.total_per_type)
    {
        sum += total.second;
        if (total.second > best)
        {
            best = total.second;
            result.type = total.first;
        }
    }
    result.share = sum > 0.0 ? best / sum : 0.0;
    result.previous_type = votes.winner;
    votes.winner = result.type;
    return result;
}
