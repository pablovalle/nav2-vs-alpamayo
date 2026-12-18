# Structured result of the SLM. Free text never goes past this point except `query`.
std_msgs/Header header   # stamp propagated from the Utterance
string action            # directions | escort | greeting | remark | abuse | unknown_place | question | request | unclear | stop | resume
string destination       # place id/alias for directions|escort, else ""
string query             # question text for question, else ""
string item              # the thing sought, copied from the words (generic NLU format: "tahini", "room 9.99"), else "";
                         # the safety node clears it unless it occurs in raw_text
string language
string raw_text          # what the person said (for logs / evaluation)
string reason            # why the safety node changed or refused the intent, else ""
float32 proc_time_s      # time spent in the stage that published this message
string source            # '' = the NLU, 'conversation' = a tool call of the conversation backend (rcpt_conversation)
