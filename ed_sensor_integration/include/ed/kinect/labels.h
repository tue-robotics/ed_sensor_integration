#ifndef ED_SENSOR_INTEGRATION_KINECT_LABELS_H_
#define ED_SENSOR_INTEGRATION_KINECT_LABELS_H_

#include <map>
#include <string>
#include <unordered_map>

/**
 * @brief What a detector label means in the object list of the environment.
 *
 * The map is written by robocup_knowledge (`rosrun robocup_knowledge detector_label_map`, see
 * robocup_knowledge/detector_labels.py) from the object list of ROBOT_ENV; it does not depend on the model (e.g.
 * YOLO), so the same map serves every detector.
 *
 * Examples, with the impuls object list and the COCO labels of YOLO:
 *
 *     detector label   kind      name
 *     "cup"            OBJECT    "cup"      an object of the list
 *     "bottle"         CATEGORY  "drink"    some drink, not known which
 *     "dining table"   DROP      ""         furniture: not segmented
 *     "laptop"         NONE      ""         matches nothing: an object without a type
 */
struct LabelTarget
{
    enum Kind
    {
        NONE,      ///< The label matches nothing: an object without a type
        OBJECT,    ///< An object of the list, e.g. "cup"
        CATEGORY,  ///< Some object of a category, e.g. "bottle" -> "drink"
        DROP       ///< Not an object to keep: a person, or the furniture the objects stand on
    };

    Kind kind = NONE;
    std::string name;  ///< Object or category name; empty for NONE and DROP
};

/**
 * @brief The form in which labels are compared: lower case, with runs of spaces, '-' and '_' as one '_'.
 *        Equal to robocup_knowledge.detector_labels.normalize.
 *
 * Example: " Dining  Table " -> "dining_table", "hair-gel" -> "hair_gel".
 */
std::string normalizeLabel(const std::string& label);

/**
 * @brief Translation of detector labels into the object list of the environment.
 */
class LabelMap
{
public:
    /**
     * @brief Load the YAML file written by robocup_knowledge's detector_label_map.
     *
     * Example, the file
     *
     *     environment: impuls
     *     labels:
     *       - {label: "bottle", kind: category, name: "drink"}
     *       - {label: "cup", kind: object, name: "cup"}
     *       - {label: "dining_table", kind: drop}
     *
     * gives a map of size 3 with the entries (normalized label -> LabelTarget)
     *
     *     "bottle"       -> {CATEGORY, "drink"}
     *     "cup"          -> {OBJECT, "cup"}
     *     "dining_table" -> {DROP, ""}
     *
     * @param filename Path of the file
     * @param error Why the file could not be loaded, e.g. "'map.yaml': label 'cup' has unknown kind 'thing'"
     * @return false when the file cannot be read; the map is then empty
     */
    bool load(const std::string& filename, std::string& error);

    /// True when no map is loaded: the labels of the model are then used as they are
    bool empty() const { return targets_.empty(); }

    /// Number of labels in the map, e.g. 3 for the example of load()
    std::size_t size() const { return targets_.size(); }

    /**
     * @brief What a detector label means; kind NONE when the label matches nothing. The label is normalized first,
     *        so the spelling of the model does not matter.
     *
     * Example, with the map of load(): lookup("Dining Table") -> {DROP, ""}, lookup("laptop") -> {NONE, ""}.
     */
    LabelTarget lookup(const std::string& label) const;

private:
    /// Normalized label -> what it means
    std::unordered_map<std::string, LabelTarget> targets_;
};

/**
 * @brief Per entity, a vote over the types its detections gave, so that one wrong detection does not change the type.
 *
 * Every detection adds its confidence to the total of its type; older totals fade with every new detection, so that
 * an object that is replaced by another one at the same place gets the new type after a few detections.
 */
class LabelVotes
{
public:
    struct Result
    {
        std::string type;           ///< Type with the highest total; on a tie the type of the latest detection
        double share = 0.0;         ///< Its share of all totals, used as the existence probability of the type
        std::string previous_type;  ///< Type that won the previous vote of the entity; empty for its first vote
    };

    /**
     * @param decay Factor the totals of an entity are multiplied with before each new detection is added
     */
    explicit LabelVotes(double decay = 0.9) : decay_(decay) {}

    /**
     * @brief Add a detection of an entity and return the type that wins.
     *
     * Example, three detections of entity "e1" (decay 0.9):
     *
     *     vote("e1", "apple", 0.8) -> totals apple 0.8               -> {type "apple", share 1.0,  previous ""}
     *     vote("e1", "apple", 0.8) -> totals apple 1.52              -> {type "apple", share 1.0,  previous "apple"}
     *     vote("e1", "cup",   0.5) -> totals apple 1.368, cup 0.5    -> {type "apple", share 0.73, previous "apple"}
     */
    Result vote(const std::string& entity_id, const std::string& type, double confidence);

    /**
     * @brief Forget the votes of an entity that no longer exists, e.g. forget("e1") after ED removed entity "e1".
     */
    void forget(const std::string& entity_id) { votes_per_entity_.erase(entity_id); }

private:
    /// The votes of one entity
    struct EntityVotes
    {
        std::map<std::string, double> total_per_type;  ///< e.g. {"apple": 1.368, "cup": 0.5}
        std::string winner;                            ///< Type that won the latest vote, e.g. "apple"
    };

    double decay_;
    std::unordered_map<std::string, EntityVotes> votes_per_entity_;  ///< Entity id -> its votes
};

#endif
